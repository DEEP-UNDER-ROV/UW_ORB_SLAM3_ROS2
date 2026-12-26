#include "stereo-slam-node.hpp"

#include <opencv2/core/core.hpp>

using std::placeholders::_1;
using std::placeholders::_2;

StereoSlamNode::StereoSlamNode(ORB_SLAM3::System* pSLAM,
                               const string& strSettingsFile,
                               const string& strDoRectify)
    : Node("ORB_SLAM3_ROS2"), m_SLAM(pSLAM) {
  stringstream ss(strDoRectify);
  ss >> boolalpha >> doRectify;

  if (doRectify) {
    cv::FileStorage fsSettings(strSettingsFile, cv::FileStorage::READ);
    if (!fsSettings.isOpened()) {
      cerr << "ERROR: Wrong path to settings" << endl;
      assert(0);
    }

    cv::Mat K_l, K_r, P_l, P_r, R_l, R_r, D_l, D_r;
    fsSettings["LEFT.K"] >> K_l;
    fsSettings["RIGHT.K"] >> K_r;

    fsSettings["LEFT.P"] >> P_l;
    fsSettings["RIGHT.P"] >> P_r;

    fsSettings["LEFT.R"] >> R_l;
    fsSettings["RIGHT.R"] >> R_r;

    fsSettings["LEFT.D"] >> D_l;
    fsSettings["RIGHT.D"] >> D_r;

    int rows_l = fsSettings["LEFT.height"];
    int cols_l = fsSettings["LEFT.width"];
    int rows_r = fsSettings["RIGHT.height"];
    int cols_r = fsSettings["RIGHT.width"];

    if (K_l.empty() || K_r.empty() || P_l.empty() || P_r.empty() ||
        R_l.empty() || R_r.empty() || D_l.empty() || D_r.empty() ||
        rows_l == 0 || rows_r == 0 || cols_l == 0 || cols_r == 0) {
      cerr << "ERROR: Calibration parameters to rectify stereo are missing!"
           << endl;
      assert(0);
    }

    cv::initUndistortRectifyMap(K_l, D_l, R_l,
                                P_l.rowRange(0, 3).colRange(0, 3),
                                cv::Size(cols_l, rows_l), CV_32F, M1l, M2l);
    cv::initUndistortRectifyMap(K_r, D_r, R_r,
                                P_r.rowRange(0, 3).colRange(0, 3),
                                cv::Size(cols_r, rows_r), CV_32F, M1r, M2r);
  }

  publish_tf_ = this->declare_parameter<bool>("publish_tf", false);
  tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

  left_sub = std::make_shared<message_filters::Subscriber<ImageMsg>>(
      this, "camera/left", rmw_qos_profile_sensor_data);
  right_sub = std::make_shared<message_filters::Subscriber<ImageMsg>>(
      this, "camera/right", rmw_qos_profile_sensor_data);

  syncApproximate =
      std::make_shared<message_filters::Synchronizer<approximate_sync_policy>>(
          approximate_sync_policy(10), *left_sub, *right_sub);
  syncApproximate->registerCallback(&StereoSlamNode::GrabStereo, this);

  cam_pose_pub_ = this->create_publisher<geometry_msgs::msg::PoseStamped>(
      "orb_slam3/pose", 10);
  pc_pub_ = this->create_publisher<sensor_msgs::msg::PointCloud2>(
      "orb_slam3/point_cloud", 10);
  pc_timer_ = this->create_wall_timer(
      std::chrono::seconds(1),
      std::bind(&StereoSlamNode::publishMapPoints, this));
}

StereoSlamNode::~StereoSlamNode() {
  // Stop all threads
  m_SLAM->Shutdown();

  // Save camera trajectory
  m_SLAM->SaveKeyFrameTrajectoryTUM("KeyFrameTrajectory.txt");
}

void StereoSlamNode::GrabStereo(const ImageMsg::SharedPtr msgLeft,
                                const ImageMsg::SharedPtr msgRight) {
  // Copy the ros rgb image message to cv::Mat.
  try {
    cv_ptrLeft = cv_bridge::toCvShare(msgLeft);
  } catch (cv_bridge::Exception& e) {
    RCLCPP_ERROR(this->get_logger(), "cv_bridge exception: %s", e.what());
    return;
  }

  // Copy the ros depth image message to cv::Mat.
  try {
    cv_ptrRight = cv_bridge::toCvShare(msgRight);
  } catch (cv_bridge::Exception& e) {
    RCLCPP_ERROR(this->get_logger(), "cv_bridge exception: %s", e.what());
    return;
  }

  Sophus::SE3f se3_pose;

  if (doRectify) {
    cv::Mat imLeft, imRight;
    cv::remap(cv_ptrLeft->image, imLeft, M1l, M2l, cv::INTER_LINEAR);
    cv::remap(cv_ptrRight->image, imRight, M1r, M2r, cv::INTER_LINEAR);
    se3_pose = m_SLAM->TrackStereo(imLeft, imRight,
                                   Utility::StampToSec(msgLeft->header.stamp));
  } else {
    se3_pose = m_SLAM->TrackStereo(cv_ptrLeft->image, cv_ptrRight->image,
                                   Utility::StampToSec(msgLeft->header.stamp));
  }

  Sophus::SE3f se3_inv = se3_pose.inverse();

  Eigen::Vector3f translation = se3_inv.translation();
  Eigen::Matrix3f rotation = se3_inv.rotationMatrix();

  Eigen::Matrix3f T_ORBSLAM_to_ROS;
  T_ORBSLAM_to_ROS << 0, 0, 1, -1, 0, 0, 0, -1, 0;

  Eigen::Vector3f translation_ros = T_ORBSLAM_to_ROS * translation;
  Eigen::Matrix3f rotation_ros =
      T_ORBSLAM_to_ROS * rotation * T_ORBSLAM_to_ROS.transpose();

  geometry_msgs::msg::PoseStamped pose_msg;
  pose_msg.header = msgLeft->header;
  pose_msg.header.frame_id = "map";

  pose_msg.pose.position.x = translation_ros.x();
  pose_msg.pose.position.y = translation_ros.y();
  pose_msg.pose.position.z = translation_ros.z();

  Eigen::Quaternionf quaternion(rotation_ros);
  pose_msg.pose.orientation.x = quaternion.x();
  pose_msg.pose.orientation.y = quaternion.y();
  pose_msg.pose.orientation.z = quaternion.z();
  pose_msg.pose.orientation.w = quaternion.w();

  cam_pose_pub_->publish(pose_msg);

  geometry_msgs::msg::TransformStamped tf_msg;
  tf_msg.header = pose_msg.header;
  tf_msg.child_frame_id = "camera_link";

  tf_msg.transform.translation.x = translation_ros.x();
  tf_msg.transform.translation.y = translation_ros.y();
  tf_msg.transform.translation.z = translation_ros.z();

  tf_msg.transform.rotation.x = quaternion.x();
  tf_msg.transform.rotation.y = quaternion.y();
  tf_msg.transform.rotation.z = quaternion.z();
  tf_msg.transform.rotation.w = quaternion.w();

  if (publish_tf_) tf_broadcaster_->sendTransform(tf_msg);
}

void StereoSlamNode::publishMapPoints() {
  std::vector<ORB_SLAM3::MapPoint*> mapPoints = m_SLAM->GetAllMapPoints();

  int valid = 0;
  for (auto mp : mapPoints) {
    if (mp && !mp->isBad()) valid++;
  }
  if (valid == 0) return;

  sensor_msgs::msg::PointCloud2 cloud;
  cloud.header.frame_id = "map";
  cloud.header.stamp = this->now();
  cloud.height = 1;
  cloud.width = valid;

  sensor_msgs::PointCloud2Modifier modifier(cloud);
  modifier.setPointCloud2FieldsByString(1, "xyz");

  sensor_msgs::PointCloud2Iterator<float> iter_x(cloud, "x");
  sensor_msgs::PointCloud2Iterator<float> iter_y(cloud, "y");
  sensor_msgs::PointCloud2Iterator<float> iter_z(cloud, "z");
  //
  Eigen::Matrix3f T_ORBSLAM_to_ROS;
  T_ORBSLAM_to_ROS << 0, 0, 1, -1, 0, 0, 0, -1, 0;

  for (auto mp : mapPoints) {
    if (!mp || mp->isBad()) continue;

    Eigen::Vector3f pos_slam = mp->GetWorldPos();
    //
    Eigen::Vector3f pos_ros = T_ORBSLAM_to_ROS * pos_slam;
    *iter_x = pos_ros(0);
    *iter_y = pos_ros(1);
    *iter_z = pos_ros(2);
    ++iter_x;
    ++iter_y;
    ++iter_z;
  }

  pc_pub_->publish(cloud);
}
