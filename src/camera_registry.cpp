// Copyright (c) AEtherCam project contributors.
//
// See camera_registry.hpp for the full contract this implements.

#include "aether_cam_driver/camera_registry.hpp"

#include <utility>

namespace aether_cam_driver
{

namespace
{
rclcpp::Logger logger()
{
  return rclcpp::get_logger("aether_cam_driver.camera_registry");
}
}  // namespace

CameraRegistry::CameraRegistry(CameraRegistryConfig config)
: config_(std::move(config))
{
}

std::string CameraRegistry::resolve_camera_id(const MacAddress & mac) const
{
  // Pure function of `mac` and the static_names configured at construction time -- does not
  // touch cameras_/mutex_, per the header's contract.
  const auto it = config_.static_names.find(mac);
  if (it != config_.static_names.end()) {
    return it->second;
  }
  // Deterministic-across-restarts fallback -- see the plan's rationale for why this beats a
  // discovery-order or assigned-IP-derived name.
  return mac_to_fallback_camera_id(mac);
}

CameraEntry * CameraRegistry::get_or_create(
  const MacAddress & mac, const ReassemblerConfig & reassembler_config,
  const std::function<rclcpp::Publisher<sensor_msgs::msg::CompressedImage>::SharedPtr(
    const std::string & camera_id)> & create_publisher)
{
  std::lock_guard<std::mutex> lock(mutex_);

  const auto existing = cameras_.find(mac);
  if (existing != cameras_.end()) {
    return &existing->second;
  }

  if (cameras_.size() >= config_.max_cameras) {
    RCLCPP_WARN(
      logger(),
      "Ignoring new camera %s: max_cameras cap (%zu) already reached",
      mac_to_colon_string(mac).c_str(), config_.max_cameras);
    return nullptr;
  }

  CameraEntry entry;
  entry.camera_id = resolve_camera_id(mac);
  entry.reassembler = std::make_unique<JpegReassembler>(mac, reassembler_config);
  entry.publisher = create_publisher(entry.camera_id);
  // assigned_ip / stream_id_unique_hex stay default-empty until learned from DHCP-lite /
  // the first observed packet, respectively (see their doc comments in the header).

  const auto inserted = cameras_.emplace(mac, std::move(entry));
  return &inserted.first->second;
}

CameraEntry * CameraRegistry::find(const MacAddress & mac)
{
  std::lock_guard<std::mutex> lock(mutex_);
  const auto it = cameras_.find(mac);
  return it != cameras_.end() ? &it->second : nullptr;
}

size_t CameraRegistry::size() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return cameras_.size();
}

size_t CameraRegistry::max_cameras() const
{
  // config_ is set once at construction and never mutated afterward, so this is safe to read
  // without taking mutex_.
  return config_.max_cameras;
}

void CameraRegistry::for_each(const std::function<void(const MacAddress &, CameraEntry &)> & fn)
{
  std::lock_guard<std::mutex> lock(mutex_);
  for (auto & kv : cameras_) {
    fn(kv.first, kv.second);
  }
}

}  // namespace aether_cam_driver
