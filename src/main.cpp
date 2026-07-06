// Copyright (c) AEtherCam project contributors.
//
// Standard rclcpp entry point: init, spin AetherCamNode, shutdown.

#include <memory>

#include "rclcpp/rclcpp.hpp"

#include "aether_cam_driver/aether_cam_node.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);

  {
    auto node = std::make_shared<aether_cam_driver::AetherCamNode>();
    rclcpp::spin(node);
  }

  rclcpp::shutdown();
  return 0;
}
