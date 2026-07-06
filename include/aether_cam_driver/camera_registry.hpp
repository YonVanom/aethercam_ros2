// Copyright (c) AEtherCam project contributors.
//
// MAC -> {camera_id, reassembler, publisher}. See the plan's "Core classes" section
// (camera_registry bullet) for the full rationale behind the camera_id resolution order.

#pragma once

#include <chrono>
#include <cstddef>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <unordered_map>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/compressed_image.hpp"

#include "aether_cam_driver/jpeg_reassembler.hpp"
#include "aether_cam_driver/mac_utils.hpp"

namespace aether_cam_driver
{

/// Everything camera_registry tracks for one discovered camera.
struct CameraEntry
{
  /// Resolved once, at creation time, via CameraRegistry::resolve_camera_id().
  std::string camera_id;
  std::unique_ptr<JpegReassembler> reassembler;
  rclcpp::Publisher<sensor_msgs::msg::CompressedImage>::SharedPtr publisher;
  /// Most recent DHCP-lite assigned IP, if any. Diagnostic only -- never used as identity,
  /// because DHCP-lite IP assignment is first-come/session-only (see the plan's rationale for
  /// why camera_id resolution does not use it).
  std::string assigned_ip;
  /// stream_id[6:8] tail learned from this camera's packets, lowercase hex (e.g. "1008").
  /// Empty until the first packet from this camera has been observed.
  std::string stream_id_unique_hex;
  /// Set to steady_clock::now() on every packet handle_packet() processes from this camera,
  /// regardless of outcome. Lets handle_camera_status() tell "still actively streaming" apart
  /// from "was streaming at some point but has gone quiet since" (e.g. the camera lost power or
  /// its link dropped and later reconnects) -- a registry entry alone doesn't age out, so without
  /// this a reconnecting camera would never be re-probed.
  std::chrono::steady_clock::time_point last_packet_at{};
  /// True if the next FRAME_COMPLETE should be logged as "streaming confirmed". Starts true (so
  /// the very first frame this camera ever completes gets logged), and handle_packet() sets it
  /// back to true whenever a packet arrives after a gap of at least stream_liveness_timeout_ms_
  /// since the previous one -- the same staleness check that governs re-probing -- so a camera
  /// that goes quiet and reconnects gets its own fresh confirmation log too, not just the first
  /// one ever. Cleared back to false once that log fires.
  bool awaiting_stream_confirmation = true;
};

/// Construction-time configuration for one CameraRegistry.
struct CameraRegistryConfig
{
  /// `max_cameras` ROS2 parameter: defensive cap on distinct MACs tracked simultaneously.
  size_t max_cameras = 8;
  /// Pre-parsed `camera_macs`/`camera_names` ROS2 parameter pair (parallel string arrays,
  /// matched by index), keyed by MAC for O(1) lookup.
  std::unordered_map<MacKey, std::string, MacAddressHash> static_names;
};

/// `unordered_map<MacKey, CameraEntry>` behind one mutex. Resolves camera_id via (1) the static
/// camera_macs/camera_names parameter map when the discovered MAC matches an entry, else (2) a
/// MAC-derived fallback name (mac_to_fallback_camera_id) -- chosen over a discovery-order or
/// assigned-IP fallback specifically because it is the only option deterministic across
/// restarts without requiring configuration (DHCP-lite IP assignment and discovery order are
/// both first-come/session-only, so either would let two cameras swap identities between runs).
/// Caps `max_cameras` defensively. Not copyable (owns unique_ptr<JpegReassembler> and live ROS
/// publishers).
class CameraRegistry
{
public:
  explicit CameraRegistry(CameraRegistryConfig config);

  CameraRegistry(const CameraRegistry &) = delete;
  CameraRegistry & operator=(const CameraRegistry &) = delete;

  /// Resolves `mac`'s camera_id: config_.static_names[mac] if present, else
  /// mac_to_fallback_camera_id(mac) (e.g. "mac_5cf8006e48"). Pure function of `mac` and the
  /// static_names configured at construction; does not consult or mutate the registry.
  std::string resolve_camera_id(const MacAddress & mac) const;

  /// Returns the existing entry for `mac` if already registered. Otherwise, if size() <
  /// max_cameras, creates one -- camera_id via resolve_camera_id(), a fresh JpegReassembler
  /// constructed from `reassembler_config`, and a publisher obtained by calling
  /// `create_publisher(camera_id)` -- registers it, and returns it. Returns nullptr without
  /// creating anything if the cap is already hit and `mac` is not already known. The returned
  /// pointer remains valid for the lifetime of the registry (or until the (not-yet-provided)
  /// removal of that entry, if that is ever added).
  CameraEntry * get_or_create(
    const MacAddress & mac, const ReassemblerConfig & reassembler_config,
    const std::function<rclcpp::Publisher<sensor_msgs::msg::CompressedImage>::SharedPtr(
      const std::string & camera_id)> & create_publisher);

  /// Looks up an already-registered camera by MAC. Returns nullptr if unknown; never creates.
  CameraEntry * find(const MacAddress & mac);

  /// Number of currently-registered cameras.
  size_t size() const;
  /// The configured cap (CameraRegistryConfig::max_cameras).
  size_t max_cameras() const;

  /// Invokes fn(mac, entry) once per registered camera, holding the internal lock for the
  /// duration of the whole sweep. Used by aether_cam_node's watchdog timer to call
  /// check_watchdog() on every camera's reassembler under one lock acquisition.
  void for_each(const std::function<void(const MacAddress &, CameraEntry &)> & fn);

private:
  mutable std::mutex mutex_;
  CameraRegistryConfig config_;
  std::unordered_map<MacKey, CameraEntry, MacAddressHash> cameras_;
};

}  // namespace aether_cam_driver
