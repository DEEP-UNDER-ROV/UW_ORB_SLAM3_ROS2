#include "orb_settings.hpp"

#include <unistd.h>

#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <stdexcept>
#include <vector>

namespace rov_slam
{
namespace
{

// cv::FileStorage refuses to write keys containing '.', which every ORB-SLAM3 key has
class OrbYaml
{
public:
  explicit OrbYaml(const std::string & path)
  : out_(path)
  {
    if (!out_) {
      throw std::runtime_error("cannot write " + path);
    }
    out_ << "%YAML:1.0\n";
  }

  void real(const std::string & key, double value) {out_ << key << ": " << formatReal(value) << '\n';}

  void integer(const std::string & key, int64_t value) {out_ << key << ": " << value << '\n';}

  void text(const std::string & key, const std::string & value)
  {
    out_ << key << ": \"" << value << "\"\n";
  }

  void matrix(const std::string & key, int rows, int cols, const std::vector<double> & data)
  {
    writeMatrixHeader(key, rows, cols, 'f');
    for (size_t i = 0; i < data.size(); ++i) {
      out_ << (i ? ", " : "") << formatReal(data[i]);
    }
    out_ << "]\n";
  }

  void matrix(const std::string & key, int rows, int cols, const std::vector<int64_t> & data)
  {
    writeMatrixHeader(key, rows, cols, 'i');
    for (size_t i = 0; i < data.size(); ++i) {
      out_ << (i ? ", " : "") << data[i];
    }
    out_ << "]\n";
  }

private:
  // Settings rejects reals written without a decimal point
  static std::string formatReal(double value)
  {
    char buf[32];
    std::snprintf(buf, sizeof(buf), "%.17g", value);
    std::string s(buf);
    if (s.find_first_of(".eEn") == std::string::npos) {
      s += ".0";
    }
    return s;
  }

  void writeMatrixHeader(const std::string & key, int rows, int cols, char dt)
  {
    out_ << key << ": !!opencv-matrix\n"
         << "   rows: " << rows << "\n"
         << "   cols: " << cols << "\n"
         << "   dt: " << dt << "\n"
         << "   data: [";
  }

  std::ofstream out_;
};

std::vector<double> declareTransform(rclcpp::Node & node, const std::string & name)
{
  const auto v = node.declare_parameter(name, std::vector<double>{});
  if (v.size() != 16) {
    throw std::runtime_error(name + " must be a row-major 4x4 (16 values)");
  }
  return v;
}

void writeCamera(
  rclcpp::Node & node, OrbYaml & yaml, const std::string & prefix,
  const std::string & key, const std::filesystem::path & mask_dir)
{
  for (const std::string k : {"fx", "fy", "cx", "cy"}) {
    const double value = node.declare_parameter(prefix + "." + k, 0.0);
    if (value <= 0.0) {
      throw std::runtime_error(prefix + "." + k + " is not set");
    }
    yaml.real(key + "." + k, value);
  }
  for (const std::string k : {"k1", "k2", "p1", "p2"}) {
    yaml.real(key + "." + k, node.declare_parameter(prefix + "." + k, 0.0));
  }

  const auto roi = node.declare_parameter(prefix + ".roi", std::vector<int64_t>{0, 0, 0, 0});
  if (roi.size() == 4 && roi[2] > 0 && roi[3] > 0) {
    yaml.matrix(key + ".ROI", 1, 4, roi);
  }

  std::filesystem::path mask = node.declare_parameter(prefix + ".mask_file", std::string{});
  if (!mask.empty()) {
    if (mask.is_relative()) {
      mask = mask_dir / mask;
    }
    if (!std::filesystem::exists(mask)) {
      throw std::runtime_error("mask not found: " + mask.string());
    }
    yaml.text(key + ".maskPath", mask.string());
  }
}

}  // namespace

std::string writeOrbSettings(rclcpp::Node & node, bool use_imu)
{
  const std::filesystem::path mask_dir = node.declare_parameter("slam.mask_dir", std::string{});

  const auto dir = std::filesystem::temp_directory_path() / "rov_slam";
  std::filesystem::create_directories(dir);
  const auto path = (dir / ("orb_settings_" + std::to_string(::getpid()) + ".yaml")).string();

  OrbYaml yaml(path);

  yaml.text("File.version", "1.0");
  yaml.text("Camera.type", node.declare_parameter("camera.type", std::string("PinHole")));

  writeCamera(node, yaml, "camera.left", "Camera1", mask_dir);
  writeCamera(node, yaml, "camera.right", "Camera2", mask_dir);

  yaml.integer("Camera.width", node.declare_parameter("camera.width", 848));
  yaml.integer("Camera.height", node.declare_parameter("camera.height", 480));
  yaml.integer("Camera.fps", node.declare_parameter("camera.fps", 30));
  yaml.integer("Camera.RGB", node.declare_parameter("slam.camera_rgb", 0));

  const auto t_lr = declareTransform(node, "camera.T_left_right");
  const double baseline = std::hypot(t_lr[3], t_lr[7], t_lr[11]);
  yaml.matrix("Stereo.T_c1_c2", 4, 4, t_lr);
  yaml.real("Stereo.b", baseline);
  yaml.real("Stereo.bf", baseline * node.get_parameter("camera.left.fx").as_double());
  yaml.real("Stereo.ThDepth", node.declare_parameter("slam.th_depth", 40.0));

  yaml.integer("ORBextractor.nFeatures", node.declare_parameter("orb.n_features", 1200));
  yaml.real("ORBextractor.scaleFactor", node.declare_parameter("orb.scale_factor", 1.2));
  yaml.integer("ORBextractor.nLevels", node.declare_parameter("orb.n_levels", 8));
  yaml.integer("ORBextractor.iniThFAST", node.declare_parameter("orb.ini_th_fast", 20));
  yaml.integer("ORBextractor.minThFAST", node.declare_parameter("orb.min_th_fast", 7));

  if (use_imu) {
    yaml.matrix("IMU.T_b_c1", 4, 4, declareTransform(node, "imu.T_body_left"));
    yaml.real("IMU.NoiseGyro", node.declare_parameter("imu.noise_gyro", 1.6e-4));
    yaml.real("IMU.NoiseAcc", node.declare_parameter("imu.noise_acc", 2.8e-3));
    yaml.real("IMU.GyroWalk", node.declare_parameter("imu.gyro_walk", 2.2e-5));
    yaml.real("IMU.AccWalk", node.declare_parameter("imu.acc_walk", 8.6e-4));
    yaml.real("IMU.Frequency", node.declare_parameter("imu.frequency", 200.0));
    yaml.integer("IMU.InsertKFsWhenLost", node.declare_parameter("slam.insert_kfs_when_lost", 0));
    yaml.integer("IMU.fastInit", node.declare_parameter("slam.imu_fast_init", 0));
  }

  yaml.real("Viewer.KeyFrameSize", node.declare_parameter("viewer.keyframe_size", 0.05));
  yaml.real("Viewer.KeyFrameLineWidth", node.declare_parameter("viewer.keyframe_line_width", 1.0));
  yaml.real("Viewer.GraphLineWidth", node.declare_parameter("viewer.graph_line_width", 0.9));
  yaml.real("Viewer.PointSize", node.declare_parameter("viewer.point_size", 2.0));
  yaml.real("Viewer.CameraSize", node.declare_parameter("viewer.camera_size", 0.08));
  yaml.real("Viewer.CameraLineWidth", node.declare_parameter("viewer.camera_line_width", 3.0));
  yaml.real("Viewer.ViewpointX", node.declare_parameter("viewer.viewpoint.x", 0.0));
  yaml.real("Viewer.ViewpointY", node.declare_parameter("viewer.viewpoint.y", -0.7));
  yaml.real("Viewer.ViewpointZ", node.declare_parameter("viewer.viewpoint.z", -1.8));
  yaml.real("Viewer.ViewpointF", node.declare_parameter("viewer.viewpoint.f", 500.0));

  return path;
}

}  // namespace rov_slam
