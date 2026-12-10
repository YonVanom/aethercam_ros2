// Copyright (c) AEtherCam project contributors.
//
// Implements aether_cam_node.hpp: wires packet capture (LibpcapPacketSource, live or offline
// replay), per-camera JPEG-over-AVTP reassembly (CameraRegistry / JpegReassembler), DHCP-lite
// discovery + the stream-start probe (live mode only), and sensor_msgs/CompressedImage
// publishing together into one rclcpp::Node. See that header's doc comments (authoritative for
// behavior) and the plan's "Core classes" (aether_cam_node bullet) / "Key ROS2 parameters"
// sections for the full rationale.

#include "aether_cam_driver/aether_cam_node.hpp"

#include <turbojpeg.h>

#include <array>
#include <chrono>
#include <cstddef>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <optional>
#include <sstream>
#include <string>
#include <system_error>
#include <unordered_map>
#include <utility>
#include <vector>

namespace aether_cam_driver
{

namespace
{

/// Period at which watchdog_timer_ sweeps every registered camera's reassembler watchdog
/// (JpegReassembler::check_watchdog()). Neither the plan's "Key ROS2 parameters" list nor
/// aether_cam_node.hpp's member list defines a separate parameter for this sweep *period* --
/// only for the per-frame watchdog *timeout* (watchdog_timeout_ms_, which check_watchdog()
/// itself consumes as the abort threshold) -- so this is a fixed implementation constant, not a
/// ROS2 parameter. 100ms keeps detection latency small relative to the ~500ms default timeout
/// while matching the poll-granularity precedent already set elsewhere in this package (e.g.
/// LibpcapPacketSource's DEFAULT_TO_MS, DhcpLiteResponder's SO_RCVTIMEO).
constexpr std::chrono::milliseconds kWatchdogSweepPeriod{100};

/// Builds the MAC -> name static map (CameraRegistryConfig::static_names) from the parallel
/// `camera_macs`/`camera_names` ROS2 parameters, matched by index. Logs a warning and returns an
/// empty map if the two arrays' lengths differ; logs a warning and skips any individual entry
/// whose MAC string fails to parse (the rest of the map is still built).
std::unordered_map<MacKey, std::string, MacAddressHash> build_static_camera_names(
  const std::vector<std::string> & camera_macs, const std::vector<std::string> & camera_names,
  const rclcpp::Logger & logger)
{
  std::unordered_map<MacKey, std::string, MacAddressHash> result;

  if (camera_macs.size() != camera_names.size()) {
    RCLCPP_WARN(
      logger,
      "camera_macs (%zu entries) and camera_names (%zu entries) have different lengths; "
      "ignoring the static camera name map entirely",
      camera_macs.size(), camera_names.size());
    return result;
  }

  for (size_t i = 0; i < camera_macs.size(); ++i) {
    const std::optional<MacAddress> mac = parse_mac_string(camera_macs[i]);
    if (!mac.has_value()) {
      RCLCPP_WARN(
        logger, "camera_macs[%zu] = '%s' is not a valid MAC address; skipping this entry",
        i, camera_macs[i].c_str());
      continue;
    }
    result.emplace(*mac, camera_names[i]);
  }

  return result;
}

/// Formats a 2-byte stream_id "unique ID" tail (AvtpHeaderFields::stream_id_unique) as lowercase
/// hex with no separators, e.g. {0x10, 0x08} -> "1008" -- matches
/// CameraEntry::stream_id_unique_hex's documented format.
std::string stream_id_unique_to_hex(const std::array<uint8_t, avtp::STREAM_ID_UNIQUE_LEN> & bytes)
{
  std::ostringstream oss;
  oss << std::hex << std::setfill('0');
  for (const uint8_t byte : bytes) {
    oss << std::setw(2) << static_cast<unsigned int>(byte);
  }
  return oss.str();
}

}  // namespace

AetherCamNode::AetherCamNode(const rclcpp::NodeOptions & options)
: rclcpp::Node("aether_cam_node", options)
{
  declare_parameters();
  load_parameters();
  start();
}

AetherCamNode::~AetherCamNode()
{
  shutdown();
}

// -------------------------------------------------------------------------------------------
// setup / teardown
// -------------------------------------------------------------------------------------------

void AetherCamNode::declare_parameters()
{
  this->declare_parameter<std::string>("management_interface", management_interface_);
  this->declare_parameter<std::string>("video_interface", video_interface_);
  this->declare_parameter<std::string>("pcap_replay_file", pcap_replay_file_);
  this->declare_parameter<int64_t>("ethertype", ethertype_);
  this->declare_parameter<std::string>("bpf_filter_override", bpf_filter_override_);
  this->declare_parameter<bool>("promiscuous", promiscuous_);
  this->declare_parameter<int64_t>("dhcp_listen_port", dhcp_listen_port_);
  this->declare_parameter<int64_t>("dhcp_client_port", dhcp_client_port_);
  this->declare_parameter<std::string>("ip_base", ip_base_);
  this->declare_parameter<int64_t>("ip_range_start", ip_range_start_);
  this->declare_parameter<int64_t>("ip_range_end", ip_range_end_);
  this->declare_parameter<int64_t>("probe_port", probe_port_);
  this->declare_parameter<int64_t>("probe_timeout_ms", probe_timeout_ms_);
  this->declare_parameter<int64_t>("stream_liveness_timeout_ms", stream_liveness_timeout_ms_);
  this->declare_parameter<bool>("ack_status_pings", ack_status_pings_);
  this->declare_parameter<std::vector<std::string>>("camera_macs", camera_macs_);
  this->declare_parameter<std::vector<std::string>>("camera_names", camera_names_);
  this->declare_parameter<int64_t>("max_cameras", max_cameras_);
  this->declare_parameter<int64_t>(
    "watchdog_max_packets_per_frame", watchdog_max_packets_per_frame_);
  this->declare_parameter<int64_t>("watchdog_timeout_ms", watchdog_timeout_ms_);
  this->declare_parameter<std::string>("dump_dir", dump_dir_);
  this->declare_parameter<bool>("exit_on_replay_eof", exit_on_replay_eof_);
  this->declare_parameter<std::string>("timestamp_source", timestamp_source_);
  this->declare_parameter<bool>("publish_raw", publish_raw_);
}

void AetherCamNode::load_parameters()
{
  this->get_parameter("management_interface", management_interface_);
  this->get_parameter("video_interface", video_interface_);
  this->get_parameter("pcap_replay_file", pcap_replay_file_);
  this->get_parameter("ethertype", ethertype_);
  this->get_parameter("bpf_filter_override", bpf_filter_override_);
  this->get_parameter("promiscuous", promiscuous_);
  this->get_parameter("dhcp_listen_port", dhcp_listen_port_);
  this->get_parameter("dhcp_client_port", dhcp_client_port_);
  this->get_parameter("ip_base", ip_base_);
  this->get_parameter("ip_range_start", ip_range_start_);
  this->get_parameter("ip_range_end", ip_range_end_);
  this->get_parameter("probe_port", probe_port_);
  this->get_parameter("probe_timeout_ms", probe_timeout_ms_);
  this->get_parameter("stream_liveness_timeout_ms", stream_liveness_timeout_ms_);
  this->get_parameter("ack_status_pings", ack_status_pings_);
  this->get_parameter("camera_macs", camera_macs_);
  this->get_parameter("camera_names", camera_names_);
  this->get_parameter("max_cameras", max_cameras_);
  this->get_parameter("watchdog_max_packets_per_frame", watchdog_max_packets_per_frame_);
  this->get_parameter("watchdog_timeout_ms", watchdog_timeout_ms_);
  this->get_parameter("dump_dir", dump_dir_);
  this->get_parameter("exit_on_replay_eof", exit_on_replay_eof_);
  this->get_parameter("timestamp_source", timestamp_source_);
  this->get_parameter("publish_raw", publish_raw_);

  replay_mode_ = !pcap_replay_file_.empty();

  // Empty means "same as management_interface_" -- the common case where the camera's control
  // channel and video stream share one VLAN. See video_interface_'s doc comment for the
  // split-VLAN case.
  if (video_interface_.empty()) {
    video_interface_ = management_interface_;
  }
}

void AetherCamNode::start()
{
  if (replay_mode_) {
    RCLCPP_INFO(
      get_logger(),
      "Starting in OFFLINE REPLAY mode: pcap_replay_file='%s' (DHCP-lite responder and "
      "stream-start prober are disabled entirely)",
      pcap_replay_file_.c_str());
    packet_source_ = std::make_unique<LibpcapPacketSource>(
      pcap_replay_file_, static_cast<uint16_t>(ethertype_), bpf_filter_override_);
  } else {
    if (management_interface_.empty()) {
      RCLCPP_ERROR(
        get_logger(),
        "Live mode requires a non-empty 'management_interface' parameter; packet capture will "
        "fail to open");
    }
    RCLCPP_INFO(
      get_logger(),
      "Starting in LIVE mode: management_interface='%s' video_interface='%s' promiscuous=%s",
      management_interface_.c_str(), video_interface_.c_str(), promiscuous_ ? "true" : "false");
    packet_source_ = std::make_unique<LibpcapPacketSource>(
      video_interface_, static_cast<uint16_t>(ethertype_), promiscuous_, bpf_filter_override_);
  }

  CameraRegistryConfig registry_config;
  registry_config.max_cameras = static_cast<size_t>(max_cameras_);
  registry_config.static_names =
    build_static_camera_names(camera_macs_, camera_names_, get_logger());
  camera_registry_ = std::make_unique<CameraRegistry>(std::move(registry_config));

  if (!replay_mode_) {
    DhcpLiteConfig dhcp_config;
    dhcp_config.interface = management_interface_;
    dhcp_config.listen_port = static_cast<uint16_t>(dhcp_listen_port_);
    dhcp_config.client_port = static_cast<uint16_t>(dhcp_client_port_);
    dhcp_config.ip_base = ip_base_;
    dhcp_config.ip_range_start = static_cast<int>(ip_range_start_);
    dhcp_config.ip_range_end = static_cast<int>(ip_range_end_);

    dhcp_responder_ = std::make_unique<DhcpLiteResponder>(
      std::move(dhcp_config),
      [this](const MacAddress & mac, const std::string & ip, bool is_new_assignment) {
        handle_dhcp_assignment(mac, ip, is_new_assignment);
      });

    status_listener_ = std::make_unique<CameraStatusListener>(
      management_interface_, static_cast<uint16_t>(probe_port_), ack_status_pings_);

    stream_prober_ = std::make_unique<StreamStartProber>(
      management_interface_, static_cast<uint16_t>(probe_port_));
  }

  if (!dump_dir_.empty()) {
    std::error_code ec;
    std::filesystem::create_directories(dump_dir_, ec);
    if (ec) {
      RCLCPP_WARN(
        get_logger(), "Failed to create dump_dir '%s' (%s); frame dumping may fail",
        dump_dir_.c_str(), ec.message().c_str());
    }
  }

  // Initialize the libjpeg-turbo decompressor before the capture thread starts (it's the only
  // thread that uses it, via publish_completed_frame). tjhandle is not thread-safe for concurrent
  // use, but publish_completed_frame runs exclusively on capture_thread_, so a single handle is
  // sufficient.
  if (publish_raw_) {
    tj_decompressor_ = tjInitDecompress();
    if (tj_decompressor_) {
      RCLCPP_INFO(
        get_logger(),
        "publish_raw is enabled: decoded raw frames will be published on "
        "'<camera_id>/image_raw' (rgb8)");
    } else {
      RCLCPP_ERROR(
        get_logger(),
        "publish_raw is enabled but tjInitDecompress() failed; raw image publishing disabled");
      publish_raw_ = false;
    }
  }

  capture_thread_ = std::thread(&AetherCamNode::capture_thread_main, this);

  if (!replay_mode_) {
    dhcp_thread_ = std::thread(&AetherCamNode::dhcp_thread_main, this);
    status_listener_thread_ = std::thread(&AetherCamNode::status_listener_thread_main, this);
    prober_thread_ = std::thread(&AetherCamNode::prober_thread_main, this);
  }

  watchdog_timer_ =
    this->create_wall_timer(kWatchdogSweepPeriod, [this]() { watchdog_timer_callback(); });
}

void AetherCamNode::shutdown()
{
  if (shutting_down_.exchange(true)) {
    return;  // Already shut down (or another thread is already shutting down) -- idempotent.
  }

  if (watchdog_timer_) {
    watchdog_timer_->cancel();
  }
  if (packet_source_) {
    packet_source_->stop();
  }
  if (dhcp_responder_) {
    dhcp_responder_->stop();
  }
  if (status_listener_) {
    status_listener_->stop();
  }
  // prober_thread_main() waits on prober_cv_, not a socket or file descriptor -- nothing else
  // wakes it, so shutting_down_ (already set above) must be paired with an explicit notify.
  prober_cv_.notify_all();

  if (capture_thread_.joinable()) {
    capture_thread_.join();
  }
  if (dhcp_thread_.joinable()) {
    dhcp_thread_.join();
  }
  if (status_listener_thread_.joinable()) {
    status_listener_thread_.join();
  }
  if (prober_thread_.joinable()) {
    prober_thread_.join();
  }

  if (camera_registry_) {
    // Per-camera final tally -- directly useful for the offline verification workflow (the plan
    // calls out "387 completed JPEGs, 0 dropped" against video.pcap as the pass/fail baseline).
    camera_registry_->for_each(
      [this](const MacAddress &, CameraEntry & entry) {
        RCLCPP_INFO(
          get_logger(), "Camera %s: completed_frame_count=%lu dropped_frame_count=%lu",
          entry.camera_id.c_str(),
          static_cast<unsigned long>(entry.reassembler->completed_frame_count()),
          static_cast<unsigned long>(entry.reassembler->dropped_frame_count()));
      });
  }

  // Destroy the turbojpeg decompressor after capture_thread_ (the only thread that uses it) has
  // been joined above.
  if (tj_decompressor_) {
    tjDestroy(static_cast<tjhandle>(tj_decompressor_));
    tj_decompressor_ = nullptr;
  }

  RCLCPP_INFO(get_logger(), "AetherCamNode shut down");
}

// -------------------------------------------------------------------------------------------
// worker threads
// -------------------------------------------------------------------------------------------

void AetherCamNode::capture_thread_main()
{
  const bool ok =
    packet_source_->run([this](const CapturedPacket & packet) { handle_packet(packet); });

  if (!ok) {
    RCLCPP_ERROR(get_logger(), "Packet source run() exited abnormally; capture thread stopping");
  }

  if (replay_mode_ && exit_on_replay_eof_ && packet_source_->at_eof()) {
    RCLCPP_INFO(
      get_logger(),
      "Replay file reached EOF and exit_on_replay_eof is true; requesting node/process shutdown");
    rclcpp::shutdown();
  }
}

void AetherCamNode::dhcp_thread_main()
{
  const bool ok = dhcp_responder_->run();
  if (!ok) {
    RCLCPP_ERROR(get_logger(), "DhcpLiteResponder run() failed to start (socket setup error)");
  }
}

void AetherCamNode::status_listener_thread_main()
{
  const bool ok =
    status_listener_->run([this](const std::string & camera_ip) { handle_camera_status(camera_ip); });
  if (!ok) {
    RCLCPP_ERROR(get_logger(), "CameraStatusListener run() failed to start (socket setup error)");
  }
}

void AetherCamNode::prober_thread_main()
{
  while (true) {
    std::pair<std::optional<MacAddress>, std::string> next;
    {
      std::unique_lock<std::mutex> lock(prober_mutex_);
      prober_cv_.wait(
        lock, [this]() { return shutting_down_.load() || !pending_probes_.empty(); });

      // Drain whatever is already queued before honoring shutdown -- a probe that was already
      // enqueued represents a camera that already sent DISCOVER and is waiting to be told to
      // stream; silently dropping it on shutdown would be surprising, and each probe attempt
      // bails out promptly on its own if stream_prober_'s socket setup fails.
      if (pending_probes_.empty()) {
        break;  // shutting_down_ is true and nothing left to drain.
      }
      next = std::move(pending_probes_.front());
      pending_probes_.pop();
    }

    const std::optional<MacAddress> & mac = next.first;
    const std::string & ip = next.second;
    if (!stream_prober_->probe(ip, std::chrono::milliseconds(probe_timeout_ms_))) {
      // probe() returning false covers both a genuine rejection (StreamStartProber::
      // PROBE_REPLY_REJECTED) and a timeout with no reply at all -- and a timeout doesn't
      // necessarily mean video isn't coming: it's a separate signal from whether AVTP packets
      // actually arrive (seen on a different thread/socket entirely), and the camera has been
      // observed to start streaming anyway after an apparent timeout. Re-check before warning so
      // a stale reply timeout doesn't get logged as a failure once it no longer means anything.
      const bool already_streaming = mac.has_value() && camera_registry_->find(*mac) != nullptr;
      if (!already_streaming) {
        if (mac.has_value()) {
          RCLCPP_WARN(
            get_logger(), "Stream-start probe to %s (%s) did not succeed",
            ip.c_str(), mac_to_colon_string(*mac).c_str());
        } else {
          RCLCPP_WARN(
            get_logger(), "Stream-start probe to %s (rediscovered, MAC unknown) did not succeed",
            ip.c_str());
        }
      }
    }
  }
}

// -------------------------------------------------------------------------------------------
// packet / event handling
// -------------------------------------------------------------------------------------------

void AetherCamNode::handle_packet(const CapturedPacket & packet)
{
  const avtp::EthVlanParseResult eth = avtp::parse_eth_and_vlan(packet.data, packet.len);
  if (!eth.valid || eth.ethertype != static_cast<uint16_t>(ethertype_)) {
    return;
  }

  const uint8_t * avtp_data = packet.data + eth.payload_offset;
  const size_t avtp_len = packet.len - eth.payload_offset;

  ReassemblerConfig reassembler_config;
  reassembler_config.watchdog_max_packets_per_frame =
    static_cast<size_t>(watchdog_max_packets_per_frame_);
  reassembler_config.watchdog_timeout = std::chrono::milliseconds(watchdog_timeout_ms_);

  CameraEntry * entry = camera_registry_->get_or_create(
    eth.src_mac, reassembler_config,
    [this](const std::string & camera_id) { return create_publisher_for_camera(camera_id); });

  if (entry == nullptr) {
    // max_cameras cap already reached and this MAC is new -- CameraRegistry already logged a
    // warning. Nothing more to do with this packet.
    return;
  }

  const auto now = std::chrono::steady_clock::now();
  if (now - entry->last_packet_at >= std::chrono::milliseconds(stream_liveness_timeout_ms_)) {
    // Same staleness threshold handle_camera_status() uses to decide "not currently streaming"
    // -- mirrored here so a camera that goes quiet and reconnects gets its own "streaming
    // confirmed" log once its next frame completes, not just the very first one ever (see
    // CameraEntry::awaiting_stream_confirmation's doc comment).
    entry->awaiting_stream_confirmation = true;
  }
  // Marks this camera as currently live regardless of outcome below -- see
  // CameraEntry::last_packet_at's doc comment for why (lets handle_camera_status() detect a
  // camera that has gone quiet and later reconnects).
  entry->last_packet_at = now;

  // Opportunistically learn stream_id_unique_hex (the per-camera-unit "unique ID" tail) from
  // this packet's AVTP header. This is independent of -- and in addition to -- the reassembler's
  // own internal header parse/validation below, because JpegReassembler does not expose its
  // parsed header fields back to callers. A failed/short parse here is harmless (simply retried
  // on the next packet); it neither gates nor duplicates the reassembler's own validation.
  if (entry->stream_id_unique_hex.empty()) {
    avtp::AvtpHeaderFields hdr{};
    if (avtp::parse_avtp_header(avtp_data, avtp_len, hdr)) {
      entry->stream_id_unique_hex = stream_id_unique_to_hex(hdr.stream_id_unique);
    }
  }

  const PacketOutcome outcome =
    entry->reassembler->on_packet(avtp_data, avtp_len, eth.src_mac, now);

  switch (outcome) {
    case PacketOutcome::FRAME_COMPLETE:
      if (entry->awaiting_stream_confirmation) {
        // First complete frame since this camera was last considered "not currently streaming"
        // (either it just connected for the first time, or reconnected after going quiet) -- the
        // strongest confirmation available that its stream is actually up, as opposed to merely
        // having sent a packet or two.
        entry->awaiting_stream_confirmation = false;
        RCLCPP_INFO(
          get_logger(), "Camera %s (%s): first complete frame received; streaming confirmed",
          entry->camera_id.c_str(), mac_to_colon_string(eth.src_mac).c_str());
      }
      publish_completed_frame(
        entry->camera_id, entry->reassembler->take_completed_frame(),
        entry->reassembler->last_completed_avtp_timestamp());
      break;
    case PacketOutcome::FRAME_DROPPED:
      RCLCPP_WARN(
        get_logger(),
        "Camera %s: dropped an in-progress frame (validation/sequence failure; "
        "dropped_frame_count=%lu)",
        entry->camera_id.c_str(),
        static_cast<unsigned long>(entry->reassembler->dropped_frame_count()));
      break;
    case PacketOutcome::FRAME_DROPPED_NEW_FRAME_STARTED:
      RCLCPP_WARN(
        get_logger(),
        "Camera %s: dropped a stalled in-progress frame because a new frame-start packet "
        "arrived (dropped_frame_count=%lu)",
        entry->camera_id.c_str(),
        static_cast<unsigned long>(entry->reassembler->dropped_frame_count()));
      break;
    case PacketOutcome::IGNORED:
    case PacketOutcome::ACCUMULATING:
      break;
  }
}

void AetherCamNode::handle_dhcp_assignment(
  const MacAddress & mac, const std::string & ip, bool is_new_assignment)
{
  if (is_new_assignment) {
    RCLCPP_INFO(
      get_logger(),
      "DHCP-lite assigned %s to %s; waiting for it to announce itself before probing",
      ip.c_str(), mac_to_colon_string(mac).c_str());
  } else {
    RCLCPP_INFO(
      get_logger(), "DHCP-lite: %s (already assigned to %s) sent another DISCOVER",
      mac_to_colon_string(mac).c_str(), ip.c_str());
  }

  // Diagnostic only (see CameraEntry::assigned_ip's doc comment): only takes effect if this MAC
  // already has a registry entry -- e.g. it previously streamed and is now being re-assigned an
  // IP after a restart. In the common first-time case the entry does not exist yet (this camera
  // has sent no AVTP packets yet), so this is frequently a harmless find() miss. Deliberately NOT
  // calling dhcp_responder_->assign_ip() from the packet-handling path to backfill this
  // speculatively: for a MAC that reached the wire via some path other than this responder's own
  // DISCOVER/OFFER exchange, that would fabricate a bogus pool allocation.
  if (CameraEntry * entry = camera_registry_->find(mac)) {
    entry->assigned_ip = ip;

    // A repeat DISCOVER for a MAC that already has an IP means its network stack just
    // reinitialized (e.g. after a brief link drop) -- assume it is no longer actually streaming
    // and reset last_packet_at to "never" (the same value a fresh CameraEntry starts with).
    // Deliberately does NOT probe from here: that stays exclusively handle_camera_status()'s job,
    // reactively, once the camera's next status ping arrives and sees this reset state -- same
    // mechanism as any other "not currently streaming" camera, just fed a hint that lets it fire
    // sooner than waiting out the full stream_liveness_timeout_ms_.
    if (!is_new_assignment) {
      entry->last_packet_at = std::chrono::steady_clock::time_point{};
    }
  }
}

bool AetherCamNode::try_enqueue_probe(const std::optional<MacAddress> & mac, const std::string & ip)
{
  const auto now = std::chrono::steady_clock::now();
  std::lock_guard<std::mutex> lock(prober_mutex_);
  const auto it = next_probe_allowed_at_.find(ip);
  if (it != next_probe_allowed_at_.end() && now < it->second) {
    return false;
  }
  next_probe_allowed_at_[ip] = now + std::chrono::milliseconds(probe_timeout_ms_);
  pending_probes_.emplace(mac, ip);
  return true;
}

void AetherCamNode::handle_camera_status(const std::string & camera_ip)
{
  if (!dhcp_responder_ || !stream_prober_) {
    return;  // Defensive only: always constructed alongside status_listener_ in live mode.
  }

  std::optional<MacAddress> mac = dhcp_responder_->find_mac_for_ip(camera_ip);
  if (!mac.has_value()) {
    // A status ping from an IP this responder never assigned in this process's lifetime -- most
    // likely a camera that was already assigned this IP in a previous run (assignments are
    // in-memory only, see DhcpLiteResponder's doc comment) and hasn't re-DISCOVERed since this
    // restart. Fall back to the kernel's ARP table before giving up on the MAC: it's already
    // resolved this camera's IP as a side effect of exchanging IP traffic with it (including
    // this very status ping), so the entry is normally there for the taking.
    mac = find_mac_via_arp_table(camera_ip, management_interface_);
    if (mac.has_value()) {
      dhcp_responder_->record_external_assignment(*mac, camera_ip);
    }
  }

  if (!mac.has_value()) {
    // ARP lookup also came up empty (e.g. the kernel's entry already expired from inactivity).
    // Protect the IP from being handed to a different, genuinely new camera, and still probe it
    // -- just without a MAC to cross-check against camera_registry_ or log.
    dhcp_responder_->note_external_ip_in_use(camera_ip);
    if (try_enqueue_probe(std::nullopt, camera_ip)) {
      RCLCPP_INFO(
        get_logger(), "%s pinged this host but its MAC could not be resolved; queuing a probe",
        camera_ip.c_str());
      prober_cv_.notify_one();
    }
    return;
  }

  if (CameraEntry * entry = camera_registry_->find(*mac)) {
    // Has a registry entry, meaning at least one AVTP packet from it has been seen at some
    // point -- but only treat it as currently streaming (and skip re-probing) if a packet has
    // arrived recently. A camera that goes quiet (lost power, link dropped) and later reconnects
    // keeps its stale registry entry forever otherwise, so without this check it would never get
    // re-probed once its status pings resume. handle_dhcp_assignment() resets last_packet_at to
    // "never" on a repeat DISCOVER for the same reason, via this same check, rather than probing
    // directly itself.
    const auto now = std::chrono::steady_clock::now();
    const auto quiet_for = now - entry->last_packet_at;
    if (quiet_for < std::chrono::milliseconds(stream_liveness_timeout_ms_)) {
      return;
    }
  }

  // Deliberately goes through try_enqueue_probe() rather than calling stream_prober_->probe()
  // directly -- see prober_thread_main()/the class doc comment for why probing must not happen
  // on this thread (status_listener_thread_), which needs to stay free to keep detecting other
  // cameras' pings. try_enqueue_probe() also skips this if `camera_ip` is still in its cooldown
  // window, so a camera pinging every 2s doesn't queue a fresh attempt on every single ping.
  if (try_enqueue_probe(mac, camera_ip)) {
    RCLCPP_INFO(
      get_logger(), "Camera %s (%s) isn't currently streaming; queuing a probe",
      camera_ip.c_str(), mac_to_colon_string(*mac).c_str());
    prober_cv_.notify_one();
  }
}

void AetherCamNode::watchdog_timer_callback()
{
  const auto now = std::chrono::steady_clock::now();
  camera_registry_->for_each(
    [this, now](const MacAddress &, CameraEntry & entry) {
      if (entry.reassembler->check_watchdog(now)) {
        RCLCPP_WARN(
          get_logger(),
          "Camera %s: watchdog aborted a stalled in-progress frame (dropped_frame_count=%lu)",
          entry.camera_id.c_str(),
          static_cast<unsigned long>(entry.reassembler->dropped_frame_count()));
      }
    });
}

// -------------------------------------------------------------------------------------------
// publishing
// -------------------------------------------------------------------------------------------

rclcpp::Publisher<sensor_msgs::msg::CompressedImage>::SharedPtr
AetherCamNode::create_publisher_for_camera(const std::string & camera_id)
{
  // Relative topic name -- resolved under this node's own namespace by normal ROS2 rules, per
  // the header's class-level doc comment. (The plan's shorthand
  // "/<image_topic_ns>/<camera_id>/image_raw/compressed" is realized here simply as "whatever
  // namespace this node is launched into", rather than as a separate dedicated parameter --
  // aether_cam_node.hpp declares no `image_topic_ns_` member, and its own doc comment is
  // explicit that the topic is relative to the node's namespace.)
  const std::string topic = camera_id + "/image_raw/compressed";
  RCLCPP_INFO(
    get_logger(), "Discovered new camera '%s'; publishing on '%s'",
    camera_id.c_str(), topic.c_str());

  if (publish_raw_) {
    // The raw twin topic: <camera_id>/image_raw (sensor_msgs/msg/Image, rgb8). Published from
    // the same capture_thread_ that publishes the compressed topic; stored in raw_publishers_
    // for lookup by publish_completed_frame().
    const std::string raw_topic = camera_id + "/image_raw";
    raw_publishers_[camera_id] =
      this->create_publisher<sensor_msgs::msg::Image>(raw_topic, rclcpp::QoS(10));
    RCLCPP_INFO(
      get_logger(), "  raw frames on '%s' (rgb8)", raw_topic.c_str());
  }

  return this->create_publisher<sensor_msgs::msg::CompressedImage>(topic, rclcpp::QoS(10));
}

void AetherCamNode::publish_completed_frame(
  const std::string & camera_id, std::vector<uint8_t> jpeg_bytes,
  uint32_t avtp_timestamp)
{
  // publish_completed_frame() is only given camera_id/jpeg_bytes/avtp_timestamp (see the header --
  // it does not receive the CameraEntry/publisher directly), so the publisher is re-derived here
  // via CameraRegistry::for_each(), the only camera_id-keyed lookup the registry exposes. Cost is
  // O(registered cameras), i.e. bounded by max_cameras (default 8) -- negligible once per
  // completed frame.
  rclcpp::Publisher<sensor_msgs::msg::CompressedImage>::SharedPtr publisher;
  camera_registry_->for_each(
    [&camera_id, &publisher](const MacAddress &, CameraEntry & entry) {
      if (!publisher && entry.camera_id == camera_id) {
        publisher = entry.publisher;
      }
    });

  if (!publisher) {
    RCLCPP_WARN(
      get_logger(),
      "No registered publisher for camera_id '%s'; dropping a completed frame (%zu bytes)",
      camera_id.c_str(), jpeg_bytes.size());
    return;
  }

  sensor_msgs::msg::CompressedImage msg;

  if (timestamp_source_ == "avtp") {
    // Hybrid timestamp: ROS2 clock seconds + AVTP nanoseconds-within-second.
    //
    // The AVTP timestamp is set by the camera's firmware at frame-capture time (nanoseconds
    // within the current second of the camera's clock). this->now() is the host's ROS2 clock
    // at reassembly-complete time. The total delay (capture → transit → reassembly → publish)
    // is typically ~35-50ms for a 14-packet JPEG at 30fps, always well under the 500ms
    // boundary-correction threshold.
    //
    // Boundary correction: if the AVTP ns is near the end of a second while the host's ns is
    // near the beginning (or vice versa), the frame was captured in the adjacent second. The
    // 500ms threshold is generous: any delay under 500ms produces a correct result, and normal
    // operation has < 50ms of delay.
    auto now = this->now();
    int64_t total_ns = now.nanoseconds();
    int64_t sec = total_ns / 1000000000LL;
    uint32_t sys_ns = static_cast<uint32_t>(total_ns % 1000000000LL);
    int64_t diff =
      static_cast<int64_t>(avtp_timestamp) - static_cast<int64_t>(sys_ns);

    constexpr int64_t HALF_SECOND_NS = 500000000;
    if (diff > HALF_SECOND_NS) {
      // avtp_ns >> sys_ns: frame was captured in the previous second.
      sec -= 1;
    } else if (diff < -HALF_SECOND_NS) {
      // avtp_ns << sys_ns: frame was captured in the next second (shouldn't normally happen,
      // but handle defensively).
      sec += 1;
    }

    msg.header.stamp.sec = static_cast<int32_t>(sec);
    msg.header.stamp.nanosec = avtp_timestamp;
  } else {
    // System time (default): reassembly-complete time.
    msg.header.stamp = this->now();
  }

  msg.header.frame_id = camera_id;
  msg.format = "jpeg";
  msg.data = std::move(jpeg_bytes);

  publisher->publish(msg);

  // Optional raw (uncompressed) publish: decode the JPEG we just published and emit a
  // sensor_msgs/msg/Image on <camera_id>/image_raw. Skipped entirely when publish_raw_ is false,
  // or when the raw topic has zero subscribers (get_subscription_count() == 0) so the decode
  // cost is only paid when someone is actually listening.
  if (publish_raw_ && tj_decompressor_) {
    const auto raw_it = raw_publishers_.find(camera_id);
    if (raw_it != raw_publishers_.end() && raw_it->second->get_subscription_count() > 0) {
      const tjhandle tj = static_cast<tjhandle>(tj_decompressor_);
      int width = 0;
      int height = 0;
      int jpeg_subsamp = 0;
      int jpeg_color_type = 0;
      if (
        tjDecompressHeader3(
          tj, msg.data.data(), msg.data.size(), &width, &height, &jpeg_subsamp,
          &jpeg_color_type) != 0) {
        RCLCPP_WARN(
          get_logger(), "Camera %s: tjDecompressHeader3 failed (%s); skipping raw publish",
          camera_id.c_str(), tjGetErrorStr2(tj));
      } else {
        sensor_msgs::msg::Image raw_msg;
        raw_msg.header = msg.header;
        raw_msg.height = static_cast<uint32_t>(height);
        raw_msg.width = static_cast<uint32_t>(width);
        raw_msg.encoding = "rgb8";
        raw_msg.is_bigendian = false;
        raw_msg.step = static_cast<uint32_t>(width) * 3u;
        raw_msg.data.resize(static_cast<size_t>(raw_msg.step) * raw_msg.height);
        if (
          tjDecompress2(
            tj, msg.data.data(), msg.data.size(), raw_msg.data.data(), width, 0, height,
            TJPF_RGB, TJFLAG_FASTDCT) != 0) {
          RCLCPP_WARN(
            get_logger(), "Camera %s: tjDecompress2 failed (%s); skipping raw publish",
            camera_id.c_str(), tjGetErrorStr2(tj));
        } else {
          raw_it->second->publish(raw_msg);
        }
      }
    }
  }

  if (!dump_dir_.empty()) {
    maybe_dump_frame(camera_id, msg.data);
  }
}

void AetherCamNode::maybe_dump_frame(
  const std::string & camera_id, const std::vector<uint8_t> & jpeg_bytes)
{
  if (dump_dir_.empty()) {
    return;
  }

  // Global (not per-camera) sequential counter, per dumped_frame_count_'s own doc comment in
  // aether_cam_node.hpp.
  std::ostringstream name;
  name << "frame_" << std::setw(5) << std::setfill('0') << dumped_frame_count_ << ".jpg";
  const std::string path = dump_dir_ + "/" + name.str();

  std::ofstream out(path, std::ios::binary | std::ios::trunc);
  if (!out.is_open()) {
    RCLCPP_WARN(
      get_logger(), "Camera %s: failed to open dump file '%s' for writing",
      camera_id.c_str(), path.c_str());
    return;
  }

  out.write(
    reinterpret_cast<const char *>(jpeg_bytes.data()),
    static_cast<std::streamsize>(jpeg_bytes.size()));
  if (!out) {
    RCLCPP_WARN(
      get_logger(), "Camera %s: error writing dump file '%s'", camera_id.c_str(), path.c_str());
  }

  ++dumped_frame_count_;
}

}  // namespace aether_cam_driver
