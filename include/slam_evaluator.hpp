#pragma once
#include <Eigen/Core>
#include <deque>
#include <fstream>
#include <iomanip>
#include <mutex>
#include <string>
#include <vector>

struct FrameMetrics {
  double timestamp = 0.0;
  int kp_left = 0;
  int kp_right = 0;
  int stereo_matches = 0;
  int tracked_matches = 0;
  int inliers = 0;
  int local_map_points = 0;
  int tracking_state = -1;
  double proc_time_ms = 0.0;
};

struct LoopClosureEvent {
  double timestamp;
  Eigen::Vector3f pos_before_correction;
  Eigen::Vector3f pos_after_correction;
  double drift() const {
    return (pos_after_correction - pos_before_correction).norm();
  }
};

struct DepthConsistency {
  double timestamp;
  double slam_z;
  double pressure_z;
  double residual() const { return slam_z - pressure_z; }
};

struct PressureSample {
  double timestamp;
  double depth_m;
};

class SlamEvaluator {
 public:
  explicit SlamEvaluator(const std::string& out_dir) : dir_(out_dir) {
    frame_file_.open(dir_ + "/frontend_metrics.csv", std::ios::out);
    frame_file_ << "timestamp,kp_left,kp_right,stereo_matches,tracked_matches,"
                   "inliers,local_map_points,tracking_state,proc_time_ms\n";

    loop_file_.open(dir_ + "/loop_closures.csv", std::ios::out);
    loop_file_ << "timestamp,x_before,y_before,z_before,x_after,y_after,z_"
                  "after,drift\n";

    depth_file_.open(dir_ + "/depth_consistency.csv", std::ios::out);
    depth_file_ << "timestamp,slam_z,pressure_z,residual\n";
  }

  ~SlamEvaluator() { writeSummary(); }

  void logFrame(const FrameMetrics& m) {
    std::lock_guard<std::mutex> lock(mtx_);
    frames_.push_back(m);
    frame_file_ << std::fixed << std::setprecision(6) << m.timestamp << ','
                << m.kp_left << ',' << m.kp_right << ',' << m.stereo_matches
                << ',' << m.tracked_matches << ',' << m.inliers << ','
                << m.local_map_points << ',' << m.tracking_state << ','
                << m.proc_time_ms << '\n';
    frame_file_.flush();
  }

  void logLoopClosure(const LoopClosureEvent& e) {
    std::lock_guard<std::mutex> lock(mtx_);
    loops_.push_back(e);
    loop_file_ << std::fixed << std::setprecision(6) << e.timestamp << ','
               << e.pos_before_correction.x() << ','
               << e.pos_before_correction.y() << ','
               << e.pos_before_correction.z() << ','
               << e.pos_after_correction.x() << ','
               << e.pos_after_correction.y() << ','
               << e.pos_after_correction.z() << ',' << e.drift() << '\n';
    loop_file_.flush();
  }

  void pushPressureSample(const PressureSample& p) {
    std::lock_guard<std::mutex> lock(pressure_mtx_);
    pressure_buf_.push_back(p);
    while (pressure_buf_.size() > 200) pressure_buf_.pop_front();
  }

  void logDepthAtTime(double timestamp, double slam_z) {
    double best_dt = 1e9;
    double matched_pz = 0.0;
    bool found = false;
    {
      std::lock_guard<std::mutex> lock(pressure_mtx_);
      for (auto& p : pressure_buf_) {
        double dt = std::abs(p.timestamp - timestamp);
        if (dt < best_dt) {
          best_dt = dt;
          matched_pz = p.depth_m;
          found = true;
        }
      }
    }
    if (!found || best_dt > 0.05) return;  // 50ms max tolerance, tune as needed

    DepthConsistency d{timestamp, slam_z, matched_pz};
    std::lock_guard<std::mutex> lock(mtx_);
    depths_.push_back(d);
    depth_file_ << std::fixed << std::setprecision(6) << d.timestamp << ','
                << d.slam_z << ',' << d.pressure_z << ',' << d.residual()
                << '\n';
    depth_file_.flush();
  }

 private:
  void writeSummary() {
    std::ofstream f(dir_ + "/summary.txt");

    if (!frames_.empty()) {
      auto mean = [&](auto get) {
        double s = 0;
        for (auto& fr : frames_) s += get(fr);
        return s / frames_.size();
      };
      int lost = 0;
      for (auto& fr : frames_)
        if (fr.tracking_state <= 0) lost++;

      f << "Frontend\n"
        << "frames: " << frames_.size() << "\n"
        << "mean kp_left: " << mean([](auto& x) { return x.kp_left; }) << "\n"
        << "mean kp_right: " << mean([](auto& x) { return x.kp_right; }) << "\n"
        << "mean stereo_matches: "
        << mean([](auto& x) { return x.stereo_matches; }) << "\n"
        << "mean tracked_matches: "
        << mean([](auto& x) { return x.tracked_matches; }) << "\n"
        << "mean inliers: " << mean([](auto& x) { return x.inliers; }) << "\n"
        << "mean proc_time_ms: " << mean([](auto& x) { return x.proc_time_ms; })
        << "\n"
        << "lost frames: " << lost << " (" << (100.0 * lost / frames_.size())
        << "%)\n\n";
    }

    if (!loops_.empty()) {
      double sum_drift = 0;
      for (auto& l : loops_) sum_drift += l.drift();
      f << "Loop Closures\n"
        << "count: " << loops_.size() << "\n"
        << "mean drift (m): " << sum_drift / loops_.size() << "\n\n";
    } else {
      f << "Loop Closures\nnone detected\n\n";
    }

    if (!depths_.empty()) {
      double sum_abs = 0, sum_sq = 0;
      for (auto& d : depths_) {
        sum_abs += std::abs(d.residual());
        sum_sq += d.residual() * d.residual();
      }
      f << "Depth Consistency (SLAM vs pressure)\n"
        << "samples: " << depths_.size() << "\n"
        << "mean abs residual (m): " << sum_abs / depths_.size() << "\n"
        << "rmse (m): " << std::sqrt(sum_sq / depths_.size()) << "\n";
    }
  }

  std::string dir_;
  std::ofstream frame_file_, loop_file_, depth_file_;
  std::vector<FrameMetrics> frames_;
  std::vector<LoopClosureEvent> loops_;
  std::vector<DepthConsistency> depths_;
  std::deque<PressureSample> pressure_buf_;
  std::mutex mtx_, pressure_mtx_;
};
