cmake_minimum_required(VERSION 3.16)
project(rov_slam)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(message_filters REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core)
find_package(orb_slam3_vendor REQUIRED)

add_library(orb_settings STATIC src/orb_settings.cpp)
target_include_directories(orb_settings PUBLIC include)
target_link_libraries(orb_settings PUBLIC opencv_core)
ament_target_dependencies(orb_settings PUBLIC rclcpp)

add_executable(mono
  src/monocular/mono.cpp
  src/monocular/monocular-slam-node.cpp)
ament_target_dependencies(mono rclcpp sensor_msgs cv_bridge)

add_executable(rgbd
  src/rgbd/rgbd.cpp
  src/rgbd/rgbd-slam-node.cpp)
ament_target_dependencies(rgbd rclcpp sensor_msgs cv_bridge message_filters)

add_executable(stereo
  src/stereo/stereo.cpp
  src/stereo/stereo-slam-node.cpp)
ament_target_dependencies(stereo
  rclcpp sensor_msgs geometry_msgs tf2_ros tf2_geometry_msgs cv_bridge message_filters)

add_executable(stereo-inertial
  src/stereo-inertial/stereo_inertial.cpp
  src/stereo-inertial/stereo_inertial_node.cpp)
ament_target_dependencies(stereo-inertial
  rclcpp sensor_msgs geometry_msgs visualization_msgs tf2_ros tf2_geometry_msgs cv_bridge)

set(SLAM_TARGETS mono rgbd stereo stereo-inertial)

foreach(target ${SLAM_TARGETS})
  target_include_directories(${target} PRIVATE include)
  target_link_libraries(${target} orb_settings orb_slam3_vendor::ORB_SLAM3)
endforeach()

install(TARGETS ${SLAM_TARGETS}
  DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY config launch mask rviz vocabulary
  DESTINATION share/${PROJECT_NAME}/)

ament_package()
