// Copyright (c) AEtherCam project contributors.
//
// Single rclcpp::Node wiring together packet capture, DHCP-lite discovery, the stream-start
// probe, per-camera reassembly, and publishing. See the plan's "Core classes" section
// (aether_cam_node bullet) and "Key ROS2 parameters" section.

#pragma once

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <memory>
#include <mutex>
#include <optional>
#include <queue>
#include <string>
#include <thread>
#include <unordered_map>
#include <utility>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/compressed_image.hpp"
#include "sensor_msgs/msg/image.hpp"

#include "aether_cam_driver/camera_registry.hpp"
#include "aether_cam_driver/camera_status_listener.hpp"
#include "aether_cam_driver/dhcp_lite_responder.hpp"
#include "aether_cam_driver/jpeg_reassembler.hpp"
#include "aether_cam_driver/libpcap_packet_source.hpp"
#include "aether_cam_driver/mac_utils.hpp"
#include "aether_cam_driver/packet_source.hpp"
#include "aether_cam_driver/stream_start_prober.hpp"

namespace aether_cam_driver
{

/// One std::thread runs the capture loop (packet_source_->run()); a second runs the DHCP-lite
/// responder (dhcp_responder_->run()); a third (status_listener_thread_) persistently listens for
/// camera status pings on the probe port; a fourth (prober_thread_) drains a queue of pending
/// stream-start probes -- all four live mode only, skipped entirely (never constructed), not just
/// no-op'd, when `pcap_replay_file` selects offline mode.
///
/// The stream-start handshake is driven reactively rather than fired once at DHCP-assignment
/// time: handle_dhcp_assignment() (dhcp_thread_) never sends or queues a probe itself. On a
/// brand-new assignment it only records bookkeeping. On a repeat DISCOVER for a MAC that already
/// has an IP -- a signal the camera's network stack just reinitialized, e.g. after a brief link
/// drop -- it resets that camera's CameraEntry::last_packet_at to "never", but still leaves the
/// actual probing to handle_camera_status(): the next status ping (which normally follows a
/// DISCOVER almost immediately) sees the reset state and queues a probe through the exact same
/// path as any other not-currently-streaming camera. CameraStatusListener (status_listener_thread_)
/// persistently listens for the camera's own periodic status pings on the probe port;
/// handle_camera_status() fires once per ping and, for any camera not currently streaming (never
/// has, was reset by a repeat DISCOVER as above, or has simply gone quiet for
/// stream_liveness_timeout_ms_ -- see CameraEntry::last_packet_at) and not already in its probe
/// cooldown window (next_probe_allowed_at_), enqueues a probe attempt onto pending_probes_,
/// drained one at a time by prober_thread_main(). This way a probe is only ever attempted once
/// the camera has already proven it's reachable (by pinging us), and keeps being retried -- at
/// most one attempt per cooldown window, not once per ping -- for as long as it keeps announcing
/// itself without actually streaming. The probe itself runs on its own thread rather than inline
/// on dhcp_thread_ or status_listener_thread_ because it can block on a socket read; those
/// threads must stay free to keep handling other cameras.
///
/// A wall-timer on the executor's own thread (watchdog_timer_) periodically sweeps every
/// registered camera's reassembler watchdog. Publishes sensor_msgs/msg/CompressedImage (format
/// "jpeg") per camera on "<camera_id>/image_raw/compressed" (relative to this node's namespace)
/// -- the standard convention for drivers that natively produce compressed data, so any
/// image_transport-based subscriber picks it up without this node depending on image_transport
/// itself.
///
/// `management_interface` (DHCP-lite/status listener/prober, all IP-level) and `video_interface`
/// (raw AVTP capture) need not be the same VLAN subinterface -- some cameras put their
/// management traffic and their video stream on different VLANs; see video_interface_'s doc
/// comment.
class AetherCamNode : public rclcpp::Node
{
public:
  explicit AetherCamNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());
  ~AetherCamNode() override;

  AetherCamNode(const AetherCamNode &) = delete;
  AetherCamNode & operator=(const AetherCamNode &) = delete;

private:
  // ---- setup / teardown ----

  /// Declares every ROS2 parameter listed below (with the defaults given), via
  /// declare_parameter().
  void declare_parameters();
  /// Reads back every declared parameter into the matching member field below, and derives
  /// replay_mode_ from whether pcap_replay_file_ is non-empty.
  void load_parameters();
  /// Constructs packet_source_ (Libpcap, live or offline per replay_mode_), camera_registry_,
  /// and -- only in live mode -- dhcp_responder_, status_listener_, and stream_prober_; starts
  /// capture_thread_ (and, in live mode, dhcp_thread_, status_listener_thread_, and
  /// prober_thread_); starts watchdog_timer_. Called once from the constructor.
  void start();
  /// Calls stop() on packet_source_ and (if live mode) dhcp_responder_ and status_listener_, sets
  /// shutting_down_ and wakes prober_thread_ (it waits on prober_cv_, not a socket, so nothing
  /// else would wake it), cancels watchdog_timer_, and joins
  /// capture_thread_/dhcp_thread_/status_listener_thread_/prober_thread_. Called from the
  /// destructor.
  void shutdown();

  // ---- worker threads ----

  /// Body of capture_thread_: calls packet_source_->run(handle_packet). In replay mode, once
  /// packet_source_->at_eof() and exit_on_replay_eof_ are both true, requests node/process
  /// shutdown after run() returns.
  void capture_thread_main();
  /// Body of dhcp_thread_ (live mode only): calls dhcp_responder_->run().
  void dhcp_thread_main();
  /// Body of status_listener_thread_ (live mode only): calls
  /// status_listener_->run(handle_camera_status).
  void status_listener_thread_main();
  /// Body of prober_thread_ (live mode only): waits on prober_cv_ for pending_probes_ to be
  /// non-empty (or shutting_down_), then pops and runs one stream_prober_->probe() at a time --
  /// deliberately serialized rather than one thread per pending probe, so concurrent probes to
  /// different cameras can never race over StreamStartProber's fixed local source port (probe_
  /// port_, bound the same way on every call) the way truly-parallel probe() calls could. Loops
  /// until shutting_down_ is set and the queue is drained. On a failed probe(), re-checks
  /// camera_registry_ before warning: the reply timeout can outlast how long it actually took the
  /// camera to start streaming, so a "failure" here may just mean the reply signal is stale, not
  /// that streaming didn't happen.
  void prober_thread_main();

  // ---- packet / event handling ----

  /// PacketCallback passed to packet_source_->run(). Parses Ethernet/VLAN
  /// (avtp::parse_eth_and_vlan) and, if the ethertype matches, looks up/creates the camera
  /// entry for the source MAC (camera_registry_->get_or_create()), stamps its
  /// CameraEntry::last_packet_at (see that field's doc comment -- this is how a camera that goes
  /// quiet and later reconnects gets re-probed), and feeds the packet to its JpegReassembler; on
  /// FRAME_COMPLETE, calls publish_completed_frame(). Runs on capture_thread_.
  void handle_packet(const CapturedPacket & packet);
  /// DhcpAssignmentCallback passed to dhcp_responder_'s constructor: records `ip` on the MAC's
  /// registry entry if one already exists (diagnostic only) and logs the assignment --
  /// distinguishing (via `is_new_assignment`) a brand-new assignment from a repeat DISCOVER for a
  /// MAC that already has one. Never itself enqueues a stream-start probe (see the class doc
  /// comment for why): for a brand-new assignment there is nothing more to do here; for a repeat
  /// DISCOVER, resets the registry entry's CameraEntry::last_packet_at to "never" (assuming the
  /// camera's network stack just reinitialized and it is no longer actually streaming) and leaves
  /// the actual probing to handle_camera_status(), reactively, on the next status ping. Runs on
  /// dhcp_thread_.
  void handle_dhcp_assignment(const MacAddress & mac, const std::string & ip, bool is_new_assignment);
  /// CameraStatusCallback passed to status_listener_'s run(): resolves `camera_ip` back to a MAC
  /// via dhcp_responder_->find_mac_for_ip(), falling back to find_mac_via_arp_table() (the
  /// kernel's own neighbor table, already populated by ordinary IP traffic with the camera) if
  /// this responder never assigned that IP itself -- e.g. it was assigned in a previous run of
  /// this node (assignments are in-memory only, see DhcpLiteResponder's doc comment). A MAC
  /// resolved via ARP is backfilled into dhcp_responder_ (record_external_assignment()) so later
  /// lookups skip straight to the fast path. If a MAC is known (either way) and either isn't in
  /// camera_registry_ at all, or is but its CameraEntry::last_packet_at is older than
  /// stream_liveness_timeout_ms_ (i.e. no AVTP packet from it recently -- it stopped streaming at
  /// some point, whether it never started, went quiet on its own, or was just reset by
  /// handle_dhcp_assignment()'s repeat-DISCOVER handling), calls try_enqueue_probe(). If no MAC
  /// could be resolved at all (e.g. the ARP entry already expired), marks the IP used via
  /// dhcp_responder_->note_external_ip_in_use() so a genuinely new camera can never be handed the
  /// same IP, and still calls try_enqueue_probe() with no known MAC -- meaning that specific
  /// camera has no registry entry to check and so keeps attempting once per cooldown window until
  /// its MAC becomes resolvable. Notifies prober_cv_ whenever try_enqueue_probe() actually queues
  /// something. Runs on status_listener_thread_, once per received status ping.
  void handle_camera_status(const std::string & camera_ip);
  /// If `ip` isn't currently in its post-probe cooldown window (next_probe_allowed_at_), reserves
  /// a new cooldown window and enqueues (mac, ip) onto pending_probes_, returning true. Otherwise
  /// leaves everything alone and returns false. Both the check and the enqueue happen under one
  /// prober_mutex_ critical section. Called from handle_camera_status().
  bool try_enqueue_probe(const std::optional<MacAddress> & mac, const std::string & ip);
  /// watchdog_timer_'s callback (runs on the node executor's thread): calls
  /// camera_registry_->for_each(...) invoking check_watchdog() on every camera's reassembler.
  void watchdog_timer_callback();

  // ---- publishing ----

  /// Creates this node's sensor_msgs/msg/CompressedImage publisher for `camera_id`, on topic
  /// "<camera_id>/image_raw/compressed". Passed into camera_registry_->get_or_create() as the
  /// `create_publisher` callback.
  rclcpp::Publisher<sensor_msgs::msg::CompressedImage>::SharedPtr create_publisher_for_camera(
    const std::string & camera_id);
  /// Builds and publishes a sensor_msgs/msg/CompressedImage (format "jpeg") for `camera_id`.
  /// When timestamp_source_ == "avtp", header.stamp uses the ROS2 clock's seconds combined with
  /// the AVTP frame-start timestamp's nanoseconds-within-second (camera-side capture precision),
  /// with boundary correction for frames captured near a second boundary. When timestamp_source_
  /// == "system", header.stamp = this->now() (reassembly-complete time). Then, if dump_dir_ is
  /// non-empty, calls maybe_dump_frame().
  void publish_completed_frame(
    const std::string & camera_id, std::vector<uint8_t> jpeg_bytes,
    uint32_t avtp_timestamp);
  /// If dump_dir_ is non-empty, writes `jpeg_bytes` to
  /// "<dump_dir_>/frame_<dumped_frame_count_, %05d>.jpg" and increments dumped_frame_count_ --
  /// for the offline verification workflow in the plan's Verification Plan.
  void maybe_dump_frame(const std::string & camera_id, const std::vector<uint8_t> & jpeg_bytes);

  // ---- parameters (names and defaults match the plan's "Key ROS2 parameters" list) ----

  std::string management_interface_;
  /// If non-empty, the raw AVTP capture socket binds here instead of `management_interface_` --
  /// for cameras whose management traffic (DHCP-lite/status pings/probe, all IP-level, needing a
  /// specific VLAN subinterface) and video stream (raw L2) are on different VLANs. Point this at
  /// a dedicated VLAN subinterface for the video VLAN (no IP needed -- see README) rather than
  /// the parent physical interface: many NICs do hardware VLAN RX filtering that silently drops
  /// frames for VLANs with no registered subinterface, and avtp::parse_eth_and_vlan()/the
  /// auto-built BPF filter (`... or (vlan and ...)`, matching any tag) already handle an
  /// arbitrary/absent VLAN tag generically regardless of which subinterface this is bound to.
  /// Empty (the default) means "same as management_interface_", for cameras whose management and
  /// video traffic share one VLAN.
  std::string video_interface_;
  std::string pcap_replay_file_;
  int64_t ethertype_ = 0x88B5;
  std::string bpf_filter_override_;
  bool promiscuous_ = false;
  int64_t dhcp_listen_port_ = 10067;
  int64_t dhcp_client_port_ = 10068;
  std::string ip_base_ = "160.48.199.0";
  int64_t ip_range_start_ = 10;
  int64_t ip_range_end_ = 126;
  int64_t probe_port_ = 30456;
  /// Per-attempt probe budget, matching StreamStartProber::DEFAULT_TIMEOUT (see that doc
  /// comment): a single send-then-wait is now the right amount of work per attempt, since
  /// handle_camera_status() only triggers an attempt in response to the camera itself having
  /// just pinged this host (proving it's reachable) and re-triggers on every subsequent ping.
  int64_t probe_timeout_ms_ = 3000;
  /// How long a registered camera can go without a single AVTP packet before
  /// handle_camera_status() treats it as no longer streaming and allows a fresh probe. Real
  /// streaming sends packets every ~33ms (30fps), so this is set far above normal jitter --
  /// large enough to never false-positive during a brief stall, small enough that a genuine
  /// reconnect (which takes at least a few seconds of its own: DHCP/ARP, then status pings) is
  /// never mistaken for "still streaming".
  int64_t stream_liveness_timeout_ms_ = 5000;
  /// If true, status_listener_ ACKs every valid status ping (see CameraStatusListener). The
  /// camera raises error 14 (PROTO_TIMEOUT) for each ping not ACKed within 1000ms.
  bool ack_status_pings_ = true;
  /// Parallel to camera_names_, matched by index; each entry is an "xx:xx:xx:xx:xx:xx" string.
  std::vector<std::string> camera_macs_;
  std::vector<std::string> camera_names_;
  int64_t max_cameras_ = 8;
  int64_t watchdog_max_packets_per_frame_ = 400;
  int64_t watchdog_timeout_ms_ = 500;
  /// Optional; empty disables frame_%05d.jpg dumping.
  std::string dump_dir_;
  /// "system" (default): header.stamp = this->now(). "avtp": header.stamp uses ROS2 clock
  /// seconds + AVTP frame-start nanoseconds-within-second, with boundary correction. The "avtp"
  /// mode gives camera-side capture precision, but only when the camera is PTP-synchronised to
  /// the same time base as the host clock: without PTP the camera clock has an arbitrary offset,
  /// so the AVTP nanoseconds (and the stamps) are meaningless. The boundary correction also
  /// assumes transit + reassembly delay < 500ms.
  std::string timestamp_source_ = "system";
  /// If true, in addition to publishing CompressedImage on `<camera_id>/image_raw/compressed`,
  /// decode each completed JPEG with libjpeg-turbo and publish the raw pixels on
  /// `<camera_id>/image_raw` (sensor_msgs/msg/Image, encoding "rgb8"). The decode is skipped
  /// entirely (even when this is true) if the raw topic currently has zero subscribers, so
  /// enabling this parameter costs nothing unless someone is actually subscribed to the raw
  /// topic.
  bool publish_raw_ = false;
  /// Test-harness convenience: only meaningful in replay mode.
  bool exit_on_replay_eof_ = false;

  /// True iff pcap_replay_file_ is non-empty; derived in load_parameters(), never itself a
  /// parameter. Selects offline mode and disables DHCP-lite + the stream-start prober entirely.
  bool replay_mode_ = false;

  // ---- collaborators ----

  std::unique_ptr<IPacketSource> packet_source_;
  std::unique_ptr<CameraRegistry> camera_registry_;
  std::unique_ptr<DhcpLiteResponder> dhcp_responder_;     ///< nullptr in replay mode
  std::unique_ptr<CameraStatusListener> status_listener_;  ///< nullptr in replay mode
  std::unique_ptr<StreamStartProber> stream_prober_;      ///< nullptr in replay mode

  std::thread capture_thread_;
  std::thread dhcp_thread_;             ///< default-constructed (not joinable) in replay mode
  std::thread status_listener_thread_;  ///< default-constructed (not joinable) in replay mode
  std::thread prober_thread_;           ///< default-constructed (not joinable) in replay mode
  rclcpp::TimerBase::SharedPtr watchdog_timer_;

  /// Queue of (mac, ip) pairs awaiting a stream-start probe, fed by handle_camera_status()
  /// (status_listener_thread_) and drained one at a time by prober_thread_main(). mac is
  /// std::nullopt for a rediscovered camera whose MAC couldn't be resolved (see
  /// handle_camera_status()'s doc comment) -- probed all the same, just without a registry
  /// cross-check or a MAC to log. prober_mutex_ guards both pending_probes_ and the
  /// shutting_down_ wakeup; prober_cv_ signals "queue non-empty or shutting down" to
  /// prober_thread_main() while it's otherwise idle-waiting.
  std::mutex prober_mutex_;
  std::condition_variable prober_cv_;
  std::queue<std::pair<std::optional<MacAddress>, std::string>> pending_probes_;
  /// Per-IP cooldown gate, guarded by prober_mutex_: try_enqueue_probe() refuses to queue another
  /// attempt for an IP already in this map with a not-yet-elapsed time. Without this, a camera
  /// pinging every 2s while it takes several seconds to actually start streaming would queue one
  /// probe per ping, most of which are redundant/wasted by the time they're drained.
  std::unordered_map<std::string, std::chrono::steady_clock::time_point> next_probe_allowed_at_;

  std::atomic<bool> shutting_down_{false};
  /// Global counter (not per-camera) used to name dump_dir_/frame_%05d.jpg files.
  uint64_t dumped_frame_count_ = 0;

  // ---- raw image publishing (publish_raw_) ----

  /// Per-camera sensor_msgs/msg/Image publisher, created alongside the CompressedImage publisher
  /// in create_publisher_for_camera() when publish_raw_ is true. Stored in a side map on this
  /// node rather than inside CameraEntry so camera_registry.hpp doesn't need to know about
  /// sensor_msgs/msg/Image. Both the creation (capture_thread_, via get_or_create's callback) and
  /// the consumption (capture_thread_, via publish_completed_frame) happen on the same thread,
  /// and the map is destroyed only after capture_thread_ is joined in shutdown(), so no mutex.
  std::unordered_map<std::string, rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr>
    raw_publishers_;

  /// libjpeg-turbo decompressor handle. Stored as void* here to avoid pulling <turbojpeg.h> into
  /// this public header (the turbojpeg include path is PRIVATE in CMakeLists.txt). Cast to
  /// tjhandle in the .cpp. Initialized in start() iff publish_raw_ is true; destroyed in
  /// shutdown() after capture_thread_ is joined (the only thread that uses it).
  void* tj_decompressor_ = nullptr;
};

}  // namespace aether_cam_driver
