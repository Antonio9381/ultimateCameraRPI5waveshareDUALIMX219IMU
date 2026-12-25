// Names the objects in the left camera's picture and publishes a box around each one.

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <cv_bridge/cv_bridge.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <sensor_msgs/image_encodings.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <vision_msgs/msg/detection2_d_array.hpp>

#include "detector.hpp"
#include "draw.hpp"
#include "labels.hpp"

using sensor_msgs::msg::Image;
using vision_msgs::msg::Detection2DArray;

namespace drone_camera
{
class ImageRecognition : public rclcpp::Node
{
public:
  explicit ImageRecognition(const rclcpp::NodeOptions & options)
  : Node("image_recognition", options)
  {
    const double max_fps = declare_parameter("max_fps", 10.0);
    min_score_ = declare_parameter("min_score", 0.4);
    const auto threads = declare_parameter("threads", 2);
    if (!(max_fps > 0.0) || !(min_score_ > 0.0 && min_score_ < 1.0) || threads < 1) {
      throw std::invalid_argument(
              "max_fps must be above 0, min_score between 0 and 1, and threads at least 1");
    }
    interval_ = std::chrono::duration_cast<Clock::duration>(
      std::chrono::duration<double>(1.0 / max_fps));
    detector_ = std::make_unique<Detector>(
      ament_index_cpp::get_package_share_directory("drone_camera_recognition") +
      "/model/efficientdet_lite0_int8.onnx", static_cast<int>(threads));

    detections_publisher_ = create_publisher<Detection2DArray>("~/detections", 10);
    image_publisher_ = create_publisher<Image>("~/image", 1);
    // Pictures are too large to arrive whole without the reliable mode.
    image_subscription_ = create_subscription<Image>(
      "/stereo/left/image_raw", rclcpp::QoS(1),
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

  void on_image(const Image::ConstSharedPtr & image)
  {
    if (!is_due()) {
      return;
    }
    std::vector<Detection> detections;
    const auto start = Clock::now();
    try {
      detections = detector_->detect(
        cv_bridge::toCvShare(image, sensor_msgs::image_encodings::RGB8)->image,
        static_cast<float>(min_score_));
    } catch (const std::exception & error) {
      RCLCPP_ERROR_THROTTLE(
        get_logger(), *get_clock(), 10000, "A picture could not be used: %s", error.what());
      return;
    }
    report_speed(std::chrono::duration<double, std::milli>(Clock::now() - start).count());

    Detection2DArray result;
    result.header = image->header;
    for (const auto & found : detections) {
      vision_msgs::msg::Detection2D detection;
      detection.header = image->header;
      detection.results.resize(1);
      detection.results[0].hypothesis.class_id = kLabels[found.label];
      detection.results[0].hypothesis.score = found.score;
      detection.bbox.center.position.x = found.box.x + found.box.width / 2;
      detection.bbox.center.position.y = found.box.y + found.box.height / 2;
      detection.bbox.size_x = found.box.width;
      detection.bbox.size_y = found.box.height;
      result.detections.push_back(std::move(detection));
    }
    // Also sent when there are none, so a listener can tell "nothing seen" from "not running".
    detections_publisher_->publish(result);

    if (image_publisher_->get_subscription_count() > 0) {
      const auto picture = cv_bridge::toCvCopy(image, sensor_msgs::image_encodings::BGR8);
      for (const auto & found : detections) {
        char score[16];
        std::snprintf(score, sizeof(score), " %.0f%%", found.score * 100);
        draw_box(
          picture->image, found.box, kLabels[found.label] + std::string(score),
          cv::Scalar(80, 220, 60), 2);
      }
      image_publisher_->publish(*picture->toImageMsg());
    }
  }

  void report_speed(double milliseconds)
  {
    total_ms_ += milliseconds;
    if (++count_ == 100) {
      RCLCPP_INFO(get_logger(), "Recognition takes %.0f ms per picture", total_ms_ / count_);
    }
  }

  double min_score_ = 0.0;
  double total_ms_ = 0.0;
  int count_ = 0;
  Clock::duration interval_{};
  Clock::time_point next_{};
  std::unique_ptr<Detector> detector_;
  rclcpp::Publisher<Detection2DArray>::SharedPtr detections_publisher_;
  rclcpp::Publisher<Image>::SharedPtr image_publisher_;
  rclcpp::Subscription<Image>::SharedPtr image_subscription_;
};
}  // namespace drone_camera

RCLCPP_COMPONENTS_REGISTER_NODE(drone_camera::ImageRecognition)
