// Finds the nearest pink racing gate in the left camera's picture and publishes where it is.
//
//   /gate/pose      position and direction of the gate, only while one is seen
//   /gate/distance  metres to its centre, for every picture. NaN means that no gate is seen
//   /gate/image     the picture with the result drawn on it, made only while someone watches

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <limits>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <std_msgs/msg/float32.hpp>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>

#include "detector.hpp"

using namespace std::chrono_literals;
using sensor_msgs::msg::CameraInfo;
using sensor_msgs::msg::Image;

namespace drone_camera_gate_detection
{
class GateDetectionNode : public rclcpp::Node
{
public:
  explicit GateDetectionNode(const rclcpp::NodeOptions & options)
  : Node("gate_detection", options)
  {
    add_length("gate_width", settings_.width, "Metres between the gate's outer pink edges, sideways");
    add_length("gate_height", settings_.height, "Metres between the gate's outer pink edges, up and down");
    add_number("hue_min", settings_.hue_min, 0, 360, "Start of the pink range, in degrees");
    add_number("hue_max", settings_.hue_max, 0, 360, "End of the pink range, in degrees");
    add_number("saturation_min", settings_.saturation_min, 0, 255, "Raise it to ignore pale colours");
    add_number("brightness_min", settings_.brightness_min, 0, 255, "Raise it to ignore dark colours");
    add_number("min_area", settings_.min_area, 1, 10000, "Smallest pink patch to use, in pixels");
    on_change_ = add_post_set_parameters_callback(
      [this](const std::vector<rclcpp::Parameter> &) {read_settings();});
    read_settings();

    // Only the newest picture matters, so nothing waits in line. "Reliable" because big pictures
    // are easily lost otherwise.
    const rclcpp::QoS newest(1);
    pose_ = create_publisher<geometry_msgs::msg::PoseStamped>("/gate/pose", newest);
    distance_ = create_publisher<std_msgs::msg::Float32>("/gate/distance", newest);
    drawing_ = create_publisher<Image>("/gate/image", newest);
    info_subscription_ = create_subscription<CameraInfo>(
      "/stereo/left/camera_info", newest,
      [this](CameraInfo::ConstSharedPtr info) {on_camera_info(*info);});
    image_subscription_ = create_subscription<Image>(
      "/stereo/left/image_raw", newest,
      [this](Image::ConstSharedPtr image) {on_image(*image);});
    report_timer_ = create_wall_timer(10s, [this] {report();});
  }

private:
  void add_length(const std::string & name, double value, const std::string & description)
  {
    rcl_interfaces::msg::ParameterDescriptor descriptor;
    descriptor.description = description;
    descriptor.floating_point_range.resize(1);
    descriptor.floating_point_range[0].from_value = 0.05;
    descriptor.floating_point_range[0].to_value = 20.0;
    declare_parameter(name, value, descriptor);
  }

  void add_number(
    const std::string & name, int value, int from, int to, const std::string & description)
  {
    rcl_interfaces::msg::ParameterDescriptor descriptor;
    descriptor.description = description;
    descriptor.integer_range.resize(1);
    descriptor.integer_range[0].from_value = from;
    descriptor.integer_range[0].to_value = to;
    descriptor.integer_range[0].step = 1;
    declare_parameter(name, value, descriptor);
  }

  void read_settings()
  {
    std::lock_guard lock(mutex_);
    settings_.width = get_parameter("gate_width").as_double();
    settings_.height = get_parameter("gate_height").as_double();
    settings_.hue_min = static_cast<int>(get_parameter("hue_min").as_int());
    settings_.hue_max = static_cast<int>(get_parameter("hue_max").as_int());
    settings_.saturation_min = static_cast<int>(get_parameter("saturation_min").as_int());
    settings_.brightness_min = static_cast<int>(get_parameter("brightness_min").as_int());
    settings_.min_area = static_cast<int>(get_parameter("min_area").as_int());
  }

  void on_camera_info(const CameraInfo & info)
  {
    if (info.k[0] <= 0) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000,
        "The camera is not calibrated, so distances can't be worked out. "
        "Run ./docker.sh calibrate --square 25");
      return;
    }
    if (info.distortion_model == "equidistant") {
      RCLCPP_ERROR_THROTTLE(
        get_logger(), *get_clock(), 5000, "Fisheye calibrations are not supported");
      return;
    }
    std::lock_guard lock(mutex_);
    camera_.emplace();
    camera_->matrix = cv::Matx33d(info.k.data());
    if (std::any_of(info.d.begin(), info.d.end(), [](double value) {return value != 0;})) {
      camera_->distortion = info.d;
    }
    calibrated_width_ = info.width;
    calibrated_height_ = info.height;
  }

  void on_image(const Image & message)
  {
    const auto started = std::chrono::steady_clock::now();
    const bool is_rgb = message.encoding == "rgb8";
    if (!is_rgb && message.encoding != "bgr8") {
      RCLCPP_ERROR_THROTTLE(
        get_logger(), *get_clock(), 5000, "Can't read '%s' pictures. Set the camera's format to BGR888",
        message.encoding.c_str());
      return;
    }
    if (message.step < message.width * 3 ||
      message.data.size() < static_cast<size_t>(message.step) * message.height ||
      message.data.empty())
    {
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 5000, "Received a broken picture");
      return;
    }

    CameraModel camera;
    GateSettings settings;
    {
      std::lock_guard lock(mutex_);
      if (!camera_) {
        return;
      }
      if (calibrated_width_ != message.width || calibrated_height_ != message.height) {
        RCLCPP_ERROR_THROTTLE(
          get_logger(), *get_clock(), 5000, "The calibration is for %ux%u pictures, but these are %ux%u",
          calibrated_width_, calibrated_height_, message.width, message.height);
        return;
      }
      camera = *camera_;
      settings = settings_;
    }

    // Uses the message's own memory, without copying it. The detector only reads it.
    const cv::Mat image(
      static_cast<int>(message.height), static_cast<int>(message.width), CV_8UC3,
      const_cast<uint8_t *>(message.data.data()), message.step);
    const auto gate = detector_.find(image, is_rgb, camera, settings);
    publish(message, gate);

    using Milliseconds = std::chrono::duration<double, std::milli>;
    ++pictures_;
    found_ += gate.has_value();
    work_ms_ += Milliseconds(std::chrono::steady_clock::now() - started).count();
    delay_ms_ += (now() - message.header.stamp).seconds() * 1000;

    if (drawing_->get_subscription_count() > 0) {
      draw(message, image, camera, gate);
    }
  }

  void publish(const Image & source, const std::optional<Gate> & gate)
  {
    if (gate) {
      auto pose = std::make_unique<geometry_msgs::msg::PoseStamped>();
      pose->header = source.header;  // when the picture was taken, and by which camera
      pose->pose.position.x = gate->centre[0];
      pose->pose.position.y = gate->centre[1];
      pose->pose.position.z = gate->centre[2];
      const auto & r = gate->rotation;
      tf2::Quaternion turn;
      tf2::Matrix3x3(
        r(0, 0), r(0, 1), r(0, 2), r(1, 0), r(1, 1), r(1, 2), r(2, 0), r(2, 1), r(2, 2))
      .getRotation(turn);
      pose->pose.orientation.x = turn.x();
      pose->pose.orientation.y = turn.y();
      pose->pose.orientation.z = turn.z();
      pose->pose.orientation.w = turn.w();
      pose_->publish(std::move(pose));
    }
    auto distance = std::make_unique<std_msgs::msg::Float32>();
    distance->data = gate ?
      static_cast<float>(gate->distance) : std::numeric_limits<float>::quiet_NaN();
    distance_->publish(std::move(distance));
  }

  // Everything counted as pink turns bright green, which shows how to set the colour range.
  void draw(
    const Image & source, const cv::Mat & image, const CameraModel & camera,
    const std::optional<Gate> & gate)
  {
    auto result = std::make_unique<Image>();
    result->header = source.header;
    result->height = source.height;
    result->width = source.width;
    result->encoding = source.encoding;
    result->step = source.width * 3;
    result->data.resize(static_cast<size_t>(result->step) * result->height);
    cv::Mat canvas(image.rows, image.cols, CV_8UC3, result->data.data());
    image.copyTo(canvas);
    canvas.setTo(cv::Scalar(0, 255, 0), detector_.mask());

    std::string text = "No gate";
    if (gate) {
      // The corners have the lens distortion removed. Put it back to match the picture.
      std::vector<cv::Point3f> rays;
      for (const auto & corner : gate->corners) {
        rays.emplace_back(
          static_cast<float>((corner.x - camera.matrix(0, 2)) / camera.matrix(0, 0)),
          static_cast<float>((corner.y - camera.matrix(1, 2)) / camera.matrix(1, 1)), 1.0f);
      }
      std::vector<cv::Point2f> seen;
      cv::projectPoints(
        rays, cv::Vec3d(), cv::Vec3d(), camera.matrix, camera.distortion, seen);
      const std::vector<cv::Point> outline(seen.begin(), seen.end());
      cv::polylines(canvas, outline, true, cv::Scalar(255, 255, 255), 2, cv::LINE_AA);
      char buffer[32];
      std::snprintf(buffer, sizeof(buffer), "%.2f m", gate->distance);
      text = buffer;
    }
    cv::putText(canvas, text, {10, 30}, cv::FONT_HERSHEY_SIMPLEX, 0.9, cv::Scalar::all(0), 5, cv::LINE_AA);
    cv::putText(canvas, text, {10, 30}, cv::FONT_HERSHEY_SIMPLEX, 0.9, cv::Scalar::all(255), 2, cv::LINE_AA);
    drawing_->publish(std::move(result));
  }

  void report()
  {
    if (pictures_ == 0) {
      RCLCPP_WARN(get_logger(), "No pictures with a calibration arrived in the last 10 s");
      return;
    }
    RCLCPP_INFO(
      get_logger(), "%.1f pictures/s, gate seen in %.0f%%, work %.1f ms, capture to result %.1f ms",
      pictures_ / 10.0, 100.0 * found_ / pictures_, work_ms_ / pictures_, delay_ms_ / pictures_);
    pictures_ = found_ = 0;
    work_ms_ = delay_ms_ = 0;
  }

  std::mutex mutex_;  // guards the settings and the camera
  GateSettings settings_;
  std::optional<CameraModel> camera_;
  uint32_t calibrated_width_ = 0, calibrated_height_ = 0;

  GateDetector detector_;
  int pictures_ = 0, found_ = 0;  // since the last report
  double work_ms_ = 0, delay_ms_ = 0;

  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pose_;
  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr distance_;
  rclcpp::Publisher<Image>::SharedPtr drawing_;
  rclcpp::Subscription<CameraInfo>::SharedPtr info_subscription_;
  rclcpp::Subscription<Image>::SharedPtr image_subscription_;
  rclcpp::TimerBase::SharedPtr report_timer_;
  PostSetParametersCallbackHandle::SharedPtr on_change_;
};
}  // namespace drone_camera_gate_detection

RCLCPP_COMPONENTS_REGISTER_NODE(drone_camera_gate_detection::GateDetectionNode)
