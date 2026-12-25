// Copyright 2026 multi_robot_nav2_minimal contributors
// SPDX-License-Identifier: Apache-2.0
#include <memory>
#include "nav2_lifecycle_manager/lifecycle_manager.hpp"
#include "rclcpp/rclcpp.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<nav2_lifecycle_manager::LifecycleManager>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
