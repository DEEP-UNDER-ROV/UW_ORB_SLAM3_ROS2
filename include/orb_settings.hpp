#pragma once

#include <string>

#include <rclcpp/rclcpp.hpp>

namespace rov_slam
{

std::string writeOrbSettings(rclcpp::Node & node, bool use_imu);

}  // namespace rov_slam
