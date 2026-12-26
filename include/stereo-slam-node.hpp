#ifndef __STEREO_SLAM_NODE_HPP__
#define __STEREO_SLAM_NODE_HPP__

#include <tf2_ros/transform_broadcaster.h>

#include <cv_bridge/cv_bridge.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>

#include "Atlas.h"
#include "Frame.h"
#include "Map.h"
#include "MapPoint.h"
#include "System.h"
#include "Tracking.h"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "message_filters/subscriber.h"
#include "message_filters/sync_policies/approximate_time.h"
#include "message_filters/synchronizer.h"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "sensor_msgs/point_cloud2_iterator.hpp"
#include "sophus/se3.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "utility.hpp"

class StereoSlamNode : public rclcpp::Node {
 public:
  StereoSlamNode(ORB_SLAM3::System* pSLAM, const string& strSettingsFile,
                 const string& strDoRectify);

  ~StereoSlamNode();

 private:
  using ImageMsg = sensor_msgs::msg::Image;
  typedef message_filters::sync_policies::ApproximateTime<
      sensor_msgs::msg::Image, sensor_msgs::msg::Image>
      approximate_sync_policy;

  void GrabStereo(const sensor_msgs::msg::Image::SharedPtr msgRGB,
                  const sensor_msgs::msg::Image::SharedPtr msgD);

  ORB_SLAM3::System* m_SLAM;

  bool doRectify;
  cv::Mat M1l, M2l, M1r, M2r;

  cv_bridge::CvImageConstPtr cv_ptrLeft;
  cv_bridge::CvImageConstPtr cv_ptrRight;

  std::shared_ptr<message_filters::Subscriber<sensor_msgs::msg::Image> >
      left_sub;
  std::shared_ptr<message_filters::Subscriber<sensor_msgs::msg::Image> >
      right_sub;

  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr cam_pose_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pc_pub_;

  rclcpp::TimerBase::SharedPtr pc_timer_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  bool publish_tf_;

  void publishMapPoints();

  std::shared_ptr<message_filters::Synchronizer<approximate_sync_policy> >
      syncApproximate;
};

#endif
