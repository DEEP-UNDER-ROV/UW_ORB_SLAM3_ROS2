#ifndef __STEREO_INERTIAL_NODE_HPP__
#define __STEREO_INERTIAL_NODE_HPP__

#include <cv_bridge/cv_bridge.hpp>

#include "Frame.h"
#include "Map.h"
#include "System.h"
#include "Tracking.h"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "sensor_msgs/point_cloud2_iterator.hpp"
#include "slam_evaluator.hpp"
#include "tf2_ros/transform_broadcaster.h"
#include "utility.hpp"

// message_filters includes for robust stereo sync
#include <message_filters/subscriber.h>
#include <message_filters/sync_policies/exact_time.h>
#include <message_filters/synchronizer.h>

#include <visualization_msgs/msg/marker.hpp>

using ImuMsg = sensor_msgs::msg::Imu;
using ImageMsg = sensor_msgs::msg::Image;

class StereoInertialNode : public rclcpp::Node {
 public:
  StereoInertialNode(ORB_SLAM3::System *pSLAM, const string &strSettingsFile,
                     const string &strDoRectify, const string &strDoEqual);
  ~StereoInertialNode();

 private:
  std::unique_ptr<SlamEvaluator> evaluator_;
  bool enable_logging_;
  bool enable_velocity_;
  void GrabImu(const ImuMsg::SharedPtr msg);
  void GrabStereo(const ImageMsg::ConstSharedPtr msgLeft,
                  const ImageMsg::ConstSharedPtr msgRight);
  cv::Mat GetImage(const ImageMsg::ConstSharedPtr msg);
  void SyncWithImu();
  void publishMapPoints();

  rclcpp::Subscription<ImuMsg>::SharedPtr subImu_;

  // Message filter setup (using ApproximateTime for hardware jitter safety)
  typedef message_filters::sync_policies::ExactTime<ImageMsg, ImageMsg>
      sync_policy;
  std::shared_ptr<message_filters::Subscriber<ImageMsg>> left_sub_;
  std::shared_ptr<message_filters::Subscriber<ImageMsg>> right_sub_;
  std::shared_ptr<message_filters::Synchronizer<sync_policy>> sync_;

  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr cam_pose_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pc_pub_;
  rclcpp::TimerBase::SharedPtr pc_timer_;
  rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr vel_marker_pub_;
  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr vel_twist_pub_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  std::string map_frame_id_;
  std::string child_frame_id_;
  bool publish_tf_;

  double cam_imu_timeshift_;

  ORB_SLAM3::System *SLAM_;
  std::thread *syncThread_;

  // IMU
  queue<ImuMsg::SharedPtr> imuBuf_;
  std::mutex bufMutex_;
  double last_imu_t_ = 0.0;
  double imu_gap_warn_ = 0.015;

  // Image (unified stereo buffer)
  queue<std::pair<ImageMsg::ConstSharedPtr, ImageMsg::ConstSharedPtr>>
      stereoBuf_;
  std::mutex bufMutexStereo_;

  bool doRectify_;
  bool doEqual_;
  cv::Mat M1l_, M2l_, M1r_, M2r_;

  bool bClahe_;
  cv::Ptr<cv::CLAHE> clahe_ = cv::createCLAHE(3.0, cv::Size(8, 8));
};

#endif
