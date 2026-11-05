#include <memory>
#include <string>

#include <rclcpp/rclcpp.hpp>

#include "System.h"
#include "orb_settings.hpp"
#include "stereo-inertial-node.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);

  auto config = std::make_shared<rclcpp::Node>("orb_slam3");
  const auto vocabulary = config->declare_parameter("slam.vocabulary_file", std::string{});
  const bool viewer = config->declare_parameter("slam.viewer", true);
  const bool rectify = config->declare_parameter("slam.rectify", false);
  const bool equalize = config->declare_parameter("slam.equalize", false);

  std::string settings;
  try {
    settings = rov_slam::writeOrbSettings(*config, true);
  } catch (const std::exception & e) {
    RCLCPP_FATAL(config->get_logger(), "%s", e.what());
    rclcpp::shutdown();
    return 1;
  }
  RCLCPP_INFO(config->get_logger(), "ORB-SLAM3 settings: %s", settings.c_str());
  config.reset();

  ORB_SLAM3::System slam(vocabulary, settings, ORB_SLAM3::System::IMU_STEREO, viewer);

  auto node = std::make_shared<StereoInertialNode>(
    &slam, settings, rectify ? "true" : "false", equalize ? "true" : "false");

  rclcpp::spin(node);

  slam.Shutdown();
  rclcpp::shutdown();
  return 0;
}
