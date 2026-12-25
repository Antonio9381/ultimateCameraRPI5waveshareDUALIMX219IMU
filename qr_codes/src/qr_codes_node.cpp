// Reads the QR codes in the left camera's picture and publishes what they say and where they are.

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <cv_bridge/cv_bridge.hpp>
#include <opencv2/imgproc.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <sensor_msgs/image_encodings.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <vision_msgs/msg/detection3_d_array.hpp>

#include "reader.hpp"

using sensor_msgs::msg::CameraInfo;
using sensor_msgs::msg::Image;
using vision_msgs::msg::Detection3DArray;

namespace drone_camera
{
namespace
{
geometry_msgs::msg::Pose to_message(const Pose & pose)
{
  geometry_msgs::msg::Pose message;
  message.position.x = pose.position[0];
  message.position.y = pose.position[1];
  message.position.z = pose.position[2];
  // Rotation matrix to quaternion, dividing by the largest part so it is never near zero.
  const auto & r = pose.rotation;
  const double squares[4] = {
    1 + r(0, 0) - r(1, 1) - r(2, 2), 1 - r(0, 0) + r(1, 1) - r(2, 2),
    1 - r(0, 0) - r(1, 1) + r(2, 2), 1 + r(0, 0) + r(1, 1) + r(2, 2)};
  const int largest = static_cast<int>(std::max_element(squares, squares + 4) - squares);
  const double sums[4][4] = {
    {squares[0], r(1, 0) + r(0, 1), r(0, 2) + r(2, 0), r(2, 1) - r(1, 2)},
    {r(1, 0) + r(0, 1), squares[1], r(2, 1) + r(1, 2), r(0, 2) - r(2, 0)},
    {r(0, 2) + r(2, 0), r(2, 1) + r(1, 2), squares[2], r(1, 0) - r(0, 1)},
    {r(2, 1) - r(1, 2), r(0, 2) - r(2, 0), r(1, 0) - r(0, 1), squares[3]}};
  const double scale = 0.5 / std::sqrt(squares[largest]);
  message.orientation.x = sums[largest][0] * scale;
  message.orientation.y = sums[largest][1] * scale;
  message.orientation.z = sums[largest][2] * scale;
  message.orientation.w = sums[largest][3] * scale;
  return message;
}

// A code can hold anything, so keep only what is safe to log and possible to draw.
std::string printable(const std::string & text, size_t longest)
{
  std::string result;
  for (const char c : text) {
    if (result.size() == longest) {
      return result + "...";
    }
    result += c >= ' ' && c <= '~' ? c : '?';
  }
  return result;
}

void draw(cv::Mat & picture, const Code & code, const std::optional<Pose> & pose)
{
  const cv::Scalar green(80, 220, 60), black(0, 0, 0);
  std::vector<cv::Point> outline(code.corners.begin(), code.corners.end());
  cv::polylines(picture, outline, true, green, 2, cv::LINE_AA);
  std::string label = printable(code.text, 24);
  if (pose) {
    char distance[24];
    std::snprintf(distance, sizeof(distance), "  %.2f m", cv::norm(pose->position));
    label += distance;
  }
  const cv::Rect box = cv::boundingRect(outline);
  const int width = cv::getTextSize(label, cv::FONT_HERSHEY_SIMPLEX, 0.55, 4, nullptr).width;
  const cv::Point at(  // moved left when it would run off the picture
    std::max(std::min(box.x, picture.cols - width - 2), 2),
    box.y > 24 ? box.y - 8 : box.y + box.height + 20);
  cv::putText(picture, label, at, cv::FONT_HERSHEY_SIMPLEX, 0.55, black, 4, cv::LINE_AA);
  cv::putText(picture, label, at, cv::FONT_HERSHEY_SIMPLEX, 0.55, green, 1, cv::LINE_AA);
}
}  // namespace

class QrCodes : public rclcpp::Node
{
public:
  explicit QrCodes(const rclcpp::NodeOptions & options)
  : Node("qr_codes", options)
  {
    size_ = declare_parameter("size", 0.10);
    const double max_fps = declare_parameter("max_fps", 10.0);
    if (!(size_ > 0.0) || !(max_fps > 0.0)) {
      throw std::invalid_argument("size and max_fps must be above 0");
    }
    interval_ = std::chrono::duration_cast<Clock::duration>(
      std::chrono::duration<double>(1.0 / max_fps));

    codes_publisher_ = create_publisher<Detection3DArray>("~/detections", 10);
    image_publisher_ = create_publisher<Image>("~/image", 1);
    // Pictures are too large to arrive whole without the reliable mode.
    const rclcpp::QoS newest_only(1);
    info_subscription_ = create_subscription<CameraInfo>(
      "/stereo/left/camera_info", newest_only,
      [this](CameraInfo::ConstSharedPtr info) {info_ = std::move(info);});
    image_subscription_ = create_subscription<Image>(
      "/stereo/left/image_raw", newest_only,
      [this](Image::ConstSharedPtr image) {on_image(image);});
  }

private:
  using Clock = std::chrono::steady_clock;

  bool is_due()
  {
    const auto now = Clock::now();
    if (now < next_) {
      return false;
    }
    // Counting from the planned time keeps the average right at any camera speed.
    next_ = std::max(next_ + interval_, now);
    return true;
  }

  // Whether the calibration can be used to measure in this picture.
  bool is_calibrated(const Image & image)
  {
    const char * problem = nullptr;
    if (!info_ || info_->k[0] <= 0.0) {
      problem = "the left camera isn't calibrated";
    } else if (info_->width != image.width || info_->height != image.height) {
      problem = "the calibration was made for another picture size";
    } else if (!info_->d.empty() && info_->distortion_model != "plumb_bob" &&
      info_->distortion_model != "rational_polynomial")
    {
      problem = "the calibration uses an unknown lens model";
    }
    if (problem) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 10000, "Codes can't be located, because %s", problem);
    }
    return !problem;
  }

  void on_image(const Image::ConstSharedPtr & image)
  {
    if (!is_due()) {
      return;
    }
    std::vector<Code> codes;
    try {
      codes = read_codes(cv_bridge::toCvShare(image, sensor_msgs::image_encodings::MONO8)->image);
    } catch (const std::exception & error) {
      RCLCPP_ERROR_THROTTLE(
        get_logger(), *get_clock(), 10000, "A picture could not be read: %s", error.what());
      return;
    }

    Detection3DArray result;
    result.header = image->header;
    std::vector<std::optional<Pose>> poses(codes.size());
    if (!codes.empty() && is_calibrated(*image)) {
      const cv::Matx33d camera_matrix(info_->k.data());
      for (size_t i = 0; i < codes.size(); ++i) {
        poses[i] = locate(codes[i].corners, size_, camera_matrix, info_->d);
        if (!poses[i]) {
          continue;
        }
        vision_msgs::msg::Detection3D detection;
        detection.header = image->header;
        detection.results.resize(1);
        detection.results[0].hypothesis.class_id = codes[i].text;
        detection.results[0].hypothesis.score = 1.0;
        detection.results[0].pose.pose = to_message(*poses[i]);
        detection.bbox.center = detection.results[0].pose.pose;
        detection.bbox.size.x = detection.bbox.size.y = size_;
        result.detections.push_back(std::move(detection));
      }
    }
    // Also sent when there are none, so a listener can tell "no codes" from "not running".
    codes_publisher_->publish(result);

    if (image_publisher_->get_subscription_count() > 0) {
      const auto picture = cv_bridge::toCvCopy(image, sensor_msgs::image_encodings::BGR8);
      for (size_t i = 0; i < codes.size(); ++i) {
        draw(picture->image, codes[i], poses[i]);
      }
      image_publisher_->publish(*picture->toImageMsg());
    }
  }

  double size_ = 0.0;
  Clock::duration interval_{};
  Clock::time_point next_{};
  CameraInfo::ConstSharedPtr info_;
  rclcpp::Publisher<Detection3DArray>::SharedPtr codes_publisher_;
  rclcpp::Publisher<Image>::SharedPtr image_publisher_;
  rclcpp::Subscription<CameraInfo>::SharedPtr info_subscription_;
  rclcpp::Subscription<Image>::SharedPtr image_subscription_;
};
}  // namespace drone_camera

RCLCPP_COMPONENTS_REGISTER_NODE(drone_camera::QrCodes)
