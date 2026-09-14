#include "stereo-inertial-node.hpp"

#include <sys/stat.h>

#include <opencv2/core/core.hpp>
#include <rclcpp/qos.hpp>

using std::placeholders::_1;
using std::placeholders::_2;

StereoInertialNode::StereoInertialNode(ORB_SLAM3::System *SLAM,
                                       const string &strSettingsFile,
                                       const string &strDoRectify,
                                       const string &strDoEqual)
    : Node("ORB_SLAM3_ROS2"), SLAM_(SLAM) {
  stringstream ss_rec(strDoRectify);
  ss_rec >> boolalpha >> doRectify_;

  stringstream ss_eq(strDoEqual);
  ss_eq >> boolalpha >> doEqual_;

  bClahe_ = doEqual_;
  std::cout << "Rectify: " << doRectify_ << std::endl;
  std::cout << "Equal: " << doEqual_ << std::endl;

  mkdir("/tmp/slam_eval", 0777);
  evaluator_ = std::make_unique<SlamEvaluator>("/tmp/slam_eval");
  this->declare_parameter<bool>("enable_logging", false);
  enable_logging_ = this->get_parameter("enable_logging").as_bool();
  this->declare_parameter<bool>("enable_velocity", false);
  enable_velocity_ = this->get_parameter("enable_velocity").as_bool();
  if (enable_logging_) {
    mkdir("/tmp/slam_eval", 0777);
    evaluator_ = std::make_unique<SlamEvaluator>("/tmp/slam_eval");
    RCLCPP_INFO(this->get_logger(),
                "SLAM Evaluator logging ENABLED at /tmp/slam_eval");
  } else {
    RCLCPP_INFO(this->get_logger(), "SLAM Evaluator logging DISABLED.");
  }
  if (doRectify_) {
    // Load settings related to stereo calibration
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
                                cv::Size(cols_l, rows_l), CV_32F, M1l_, M2l_);
    cv::initUndistortRectifyMap(K_r, D_r, R_r,
                                P_r.rowRange(0, 3).colRange(0, 3),
                                cv::Size(cols_r, rows_r), CV_32F, M1r_, M2r_);
  }

  // Frame IDs, configurable per-instance so multiple SLAM nodes don't collide
  // in TF
  this->declare_parameter<std::string>("map_frame_id", "map");
  this->declare_parameter<std::string>("child_frame_id", "camera_link");
  this->declare_parameter<double>("cam_imu_timeshift", -0.0011277133958297952);

  map_frame_id_ = this->get_parameter("map_frame_id").as_string();
  child_frame_id_ = this->get_parameter("child_frame_id").as_string();
  cam_imu_timeshift_ = this->get_parameter("cam_imu_timeshift").as_double();

  tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
  cam_pose_pub_ = this->create_publisher<geometry_msgs::msg::PoseStamped>(
      "orb_slam3/pose", 10);
  if (enable_velocity_) {
    vel_twist_pub_ = this->create_publisher<geometry_msgs::msg::TwistStamped>(
        "orb_slam3/velocity", 10);
    vel_marker_pub_ = this->create_publisher<visualization_msgs::msg::Marker>(
        "orb_slam3/velocity_marker", 10);
  }
  pc_pub_ = this->create_publisher<sensor_msgs::msg::PointCloud2>(
      "orb_slam3/point_cloud", 10);
  pc_timer_ = this->create_wall_timer(
      std::chrono::seconds(1),
      std::bind(&StereoInertialNode::publishMapPoints, this));

  subImu_ = this->create_subscription<ImuMsg>(
      "imu", rclcpp::SensorDataQoS(),
      std::bind(&StereoInertialNode::GrabImu, this, _1));

  // Initialize the message_filters subscribers (Best Effort QoS for standard
  // image topics)
  left_sub_ = std::make_shared<message_filters::Subscriber<ImageMsg>>(
      this, "camera/left", rmw_qos_profile_sensor_data);
  right_sub_ = std::make_shared<message_filters::Subscriber<ImageMsg>>(
      this, "camera/right", rmw_qos_profile_sensor_data);

  // Initialize the approximate time synchronizer with a queue size of 10
  sync_ = std::make_shared<message_filters::Synchronizer<sync_policy>>(
      sync_policy(10), *left_sub_, *right_sub_);

  // Register callback directly with the class method pointer (no std::bind
  // needed)
  sync_->registerCallback(&StereoInertialNode::GrabStereo, this);

  syncThread_ = new std::thread(&StereoInertialNode::SyncWithImu, this);
}

StereoInertialNode::~StereoInertialNode() {
  // Delete sync thread
  syncThread_->join();
  delete syncThread_;

  // Stop all threads
  SLAM_->Shutdown();

  // Save camera trajectory
  SLAM_->SaveKeyFrameTrajectoryTUM("KeyFrameTrajectory.txt");
}

void StereoInertialNode::GrabImu(const ImuMsg::SharedPtr msg) {
  bufMutex_.lock();
  imuBuf_.push(msg);
  bufMutex_.unlock();
}

void StereoInertialNode::GrabStereo(const ImageMsg::ConstSharedPtr msgLeft,
                                    const ImageMsg::ConstSharedPtr msgRight) {
  bufMutexStereo_.lock();
  stereoBuf_.push(std::make_pair(msgLeft, msgRight));
  bufMutexStereo_.unlock();
}

cv::Mat StereoInertialNode::GetImage(const ImageMsg::ConstSharedPtr msg) {
  // Copy the ros image message to cv::Mat.
  cv_bridge::CvImageConstPtr cv_ptr;

  try {
    cv_ptr = cv_bridge::toCvShare(msg, sensor_msgs::image_encodings::MONO8);
  } catch (cv_bridge::Exception &e) {
    RCLCPP_ERROR(this->get_logger(), "cv_bridge exception: %s", e.what());
  }

  if (cv_ptr->image.type() == 0) {
    return cv_ptr->image.clone();
  } else {
    std::cerr << "Error image type" << std::endl;
    return cv_ptr->image.clone();
  }
}

void StereoInertialNode::SyncWithImu() {
  const double maxTimeDiff = 0.01;  // 10ms threshold

  while (1) {
    cv::Mat imLeft, imRight;
    double tImLeft = 0, tImRight = 0;

    if (!stereoBuf_.empty() && !imuBuf_.empty()) {
      bufMutexStereo_.lock();
      auto stereoPair = stereoBuf_.front();

      tImLeft = Utility::StampToSec(stereoPair.first->header.stamp);
      tImRight = Utility::StampToSec(stereoPair.second->header.stamp);

      if (std::abs(tImLeft - tImRight) > maxTimeDiff) {
        std::cout << "big time difference: " << std::abs(tImLeft - tImRight)
                  << " sec. Dropping pair." << std::endl;
        stereoBuf_.pop();
        bufMutexStereo_.unlock();
        continue;
      }

      double tImLeft_aligned = tImLeft + cam_imu_timeshift_;

      bufMutex_.lock();

      if (tImLeft_aligned <
          Utility::StampToSec(imuBuf_.front()->header.stamp)) {
        bufMutex_.unlock();
        stereoBuf_.pop();
        bufMutexStereo_.unlock();
        continue;
      }

      if (tImLeft_aligned > Utility::StampToSec(imuBuf_.back()->header.stamp)) {
        bufMutex_.unlock();
        bufMutexStereo_.unlock();
        std::chrono::milliseconds tSleep(1);
        std::this_thread::sleep_for(tSleep);
        continue;
      }

      vector<ORB_SLAM3::IMU::Point> vImuMeas;
      vImuMeas.clear();
      while (!imuBuf_.empty() &&
             Utility::StampToSec(imuBuf_.front()->header.stamp) <=
                 tImLeft_aligned) {
        double t = Utility::StampToSec(imuBuf_.front()->header.stamp);
        cv::Point3f acc(imuBuf_.front()->linear_acceleration.x,
                        imuBuf_.front()->linear_acceleration.y,
                        imuBuf_.front()->linear_acceleration.z);
        cv::Point3f gyr(imuBuf_.front()->angular_velocity.x,
                        imuBuf_.front()->angular_velocity.y,
                        imuBuf_.front()->angular_velocity.z);
        vImuMeas.push_back(ORB_SLAM3::IMU::Point(acc, gyr, t));
        imuBuf_.pop();
      }
      bufMutex_.unlock();

      imLeft = GetImage(stereoPair.first);
      imRight = GetImage(stereoPair.second);
      stereoBuf_.pop();
      bufMutexStereo_.unlock();

      auto t_start = std::chrono::steady_clock::now();
      if (bClahe_) {
        clahe_->apply(imLeft, imLeft);
        clahe_->apply(imRight, imRight);
      }

      if (doRectify_) {
        cv::remap(imLeft, imLeft, M1l_, M2l_, cv::INTER_LINEAR);
        cv::remap(imRight, imRight, M1r_, M2r_, cv::INTER_LINEAR);
      }

      Sophus::SE3f se3_pose =
          SLAM_->TrackStereo(imLeft, imRight, tImLeft_aligned, vImuMeas);

      auto t_end = std::chrono::steady_clock::now();

      FrameMetrics m;
      m.timestamp = tImLeft_aligned;
      m.kp_left = SLAM_->GetTrackingFrameN();
      m.kp_right = SLAM_->GetTrackingFrameNright();
      int valid_tracked_matches = 0;
      std::vector<ORB_SLAM3::MapPoint *> tracked_mps =
          SLAM_->GetTrackedMapPoints();
      for (auto mp : tracked_mps) {
        if (mp != nullptr && !mp->isBad()) {
          valid_tracked_matches++;
        }
      }
      m.tracked_matches = valid_tracked_matches;
      m.inliers = SLAM_->GetMatchesInliers();
      m.local_map_points = SLAM_->GetAllMapPoints().size();
      m.tracking_state = static_cast<int>(SLAM_->GetTrackingState());
      m.proc_time_ms =
          std::chrono::duration<double, std::milli>(t_end - t_start).count();
      evaluator_->logFrame(m);

      if (SLAM_->GetTrackingState() == ORB_SLAM3::Tracking::OK) {
        Sophus::SE3f se3_inv = se3_pose.inverse();
        Eigen::Vector3f translation = se3_inv.translation();
        Eigen::Matrix3f rotation = se3_inv.rotationMatrix();

        Eigen::Matrix3f T_Optical_to_FLU;
        T_Optical_to_FLU << 0, 0, 1, -1, 0, 0, 0, -1, 0;

        Eigen::Vector3f translation_ros = translation;
        Eigen::Matrix3f rotation_ros = rotation * T_Optical_to_FLU.transpose();
        Eigen::Quaternionf quaternion(rotation_ros);

        rclcpp::Time stamp(static_cast<int64_t>(tImLeft * 1e9), RCL_ROS_TIME);

        geometry_msgs::msg::PoseStamped pose_msg;
        pose_msg.header.stamp = stamp;
        pose_msg.header.frame_id = map_frame_id_;
        pose_msg.pose.position.x = translation_ros.x();
        pose_msg.pose.position.y = translation_ros.y();
        pose_msg.pose.position.z = translation_ros.z();
        pose_msg.pose.orientation.x = quaternion.x();
        pose_msg.pose.orientation.y = quaternion.y();
        pose_msg.pose.orientation.z = quaternion.z();
        pose_msg.pose.orientation.w = quaternion.w();
        cam_pose_pub_->publish(pose_msg);

        geometry_msgs::msg::TransformStamped tf_msg;
        tf_msg.header = pose_msg.header;
        tf_msg.child_frame_id = child_frame_id_;
        tf_msg.transform.translation.x = translation_ros.x();
        tf_msg.transform.translation.y = translation_ros.y();
        tf_msg.transform.translation.z = translation_ros.z();
        tf_msg.transform.rotation.x = quaternion.x();
        tf_msg.transform.rotation.y = quaternion.y();
        tf_msg.transform.rotation.z = quaternion.z();
        tf_msg.transform.rotation.w = quaternion.w();
        tf_broadcaster_->sendTransform(tf_msg);
        if (SLAM_->HasCurrentVelocity() && enable_velocity_) {
          Eigen::Vector3f vel_world =
              SLAM_->GetCurrentVelocity();  // already world-frame, no rotation
                                            // needed

          geometry_msgs::msg::TwistStamped twist_msg;
          twist_msg.header.stamp = stamp;
          twist_msg.header.frame_id = map_frame_id_;
          twist_msg.twist.linear.x = vel_world.x();
          twist_msg.twist.linear.y = vel_world.y();
          twist_msg.twist.linear.z = vel_world.z();
          // angular velocity not tracked by ORB-SLAM3's state vector; leave
          // zeroed
          vel_twist_pub_->publish(twist_msg);

          visualization_msgs::msg::Marker marker;
          marker.header.stamp = stamp;
          marker.header.frame_id = map_frame_id_;
          marker.ns = "orb_slam3_velocity";
          marker.id = 0;
          marker.type = visualization_msgs::msg::Marker::ARROW;
          marker.action = visualization_msgs::msg::Marker::ADD;

          geometry_msgs::msg::Point p_start, p_end;
          p_start.x = translation_ros.x();
          p_start.y = translation_ros.y();
          p_start.z = translation_ros.z();

          // Scale factor so the arrow is visible even for slow motion; tune to
          // your scene scale
          constexpr float kVelArrowScale = 1.0f;
          p_end.x = translation_ros.x() + vel_world.x() * kVelArrowScale;
          p_end.y = translation_ros.y() + vel_world.y() * kVelArrowScale;
          p_end.z = translation_ros.z() + vel_world.z() * kVelArrowScale;

          marker.points.push_back(p_start);
          marker.points.push_back(p_end);

          marker.scale.x = 0.03;  // shaft diameter
          marker.scale.y = 0.06;  // head diameter
          marker.scale.z = 0.0;   // unused when points.size()==2

          marker.color.r = 1.0f;
          marker.color.g = 0.2f;
          marker.color.b = 0.0f;
          marker.color.a = 1.0f;

          marker.lifetime = rclcpp::Duration::from_seconds(
              0.2);  // auto-expire if updates stop

          vel_marker_pub_->publish(marker);
        }
      }
    }

    std::chrono::milliseconds tSleep(1);
    std::this_thread::sleep_for(tSleep);
  }
}

void StereoInertialNode::publishMapPoints() {
  std::vector<ORB_SLAM3::MapPoint *> mapPoints = SLAM_->GetAllMapPoints();

  int valid = 0;
  for (auto mp : mapPoints) {
    if (mp && !mp->isBad()) valid++;
  }
  if (valid == 0) return;

  sensor_msgs::msg::PointCloud2 cloud;
  cloud.header.frame_id = map_frame_id_;
  cloud.header.stamp = this->now();
  cloud.height = 1;
  cloud.width = valid;

  sensor_msgs::PointCloud2Modifier modifier(cloud);
  modifier.setPointCloud2FieldsByString(1, "xyz");

  sensor_msgs::PointCloud2Iterator<float> iter_x(cloud, "x");
  sensor_msgs::PointCloud2Iterator<float> iter_y(cloud, "y");
  sensor_msgs::PointCloud2Iterator<float> iter_z(cloud, "z");

  for (auto mp : mapPoints) {
    if (!mp || mp->isBad()) continue;

    Eigen::Vector3f pos_slam = mp->GetWorldPos();

    *iter_x = pos_slam(0);
    *iter_y = pos_slam(1);
    *iter_z = pos_slam(2);
    ++iter_x;
    ++iter_y;
    ++iter_z;
  }

  pc_pub_->publish(cloud);
}
