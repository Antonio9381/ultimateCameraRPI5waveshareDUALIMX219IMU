// Names the hand gestures in the left camera's picture. It only reports them. What a gesture
// means for the drone is for another program to decide.

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <cv_bridge/cv_bridge.hpp>
#include <opencv2/imgproc.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <sensor_msgs/image_encodings.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <std_msgs/msg/string.hpp>
#include <vision_msgs/msg/detection2_d_array.hpp>

#include "recognizer.hpp"

using sensor_msgs::msg::Image;
using std_msgs::msg::String;
using vision_msgs::msg::Detection2DArray;

namespace drone_camera
{
namespace
{
using Clock = std::chrono::steady_clock;

cv::Rect2d box_around(const Hand & hand)
{
  cv::Point2d low = hand.points[0], high = low;
  for (const auto & point : hand.points) {
    low = {std::min<double>(low.x, point.x), std::min<double>(low.y, point.y)};
    high = {std::max<double>(high.x, point.x), std::max<double>(high.y, point.y)};
  }
  return {low, high};
}

void draw(cv::Mat & picture, const Hand & hand)
{
  const cv::Scalar green(80, 220, 60), black(0, 0, 0);
  constexpr int bones[][2] = {
    {0, 1}, {1, 2}, {2, 3}, {3, 4}, {0, 5}, {5, 6}, {6, 7}, {7, 8}, {5, 9}, {9, 10}, {10, 11},
    {11, 12}, {9, 13}, {13, 14}, {14, 15}, {15, 16}, {13, 17}, {17, 18}, {18, 19}, {19, 20},
    {0, 17}};
  for (const auto & bone : bones) {
    cv::line(
      picture, cv::Point(hand.points[bone[0]]), cv::Point(hand.points[bone[1]]), green, 2,
      cv::LINE_AA);
  }
  char label[48];
  std::snprintf(label, sizeof(label), "%s %.0f%%", hand.gesture.c_str(), hand.score * 100);
  const cv::Rect box = box_around(hand);
  const int width = cv::getTextSize(label, cv::FONT_HERSHEY_SIMPLEX, 0.55, 4, nullptr).width;
  const cv::Point at(  // moved left when it would run off the picture
    std::max(std::min(box.x, picture.cols - width - 2), 2),
    box.y > 24 ? box.y - 8 : std::min(box.y + box.height + 20, picture.rows - 6));
  cv::putText(picture, label, at, cv::FONT_HERSHEY_SIMPLEX, 0.55, black, 4, cv::LINE_AA);
  cv::putText(picture, label, at, cv::FONT_HERSHEY_SIMPLEX, 0.55, green, 1, cv::LINE_AA);
}

// Passes on a change only once it has lasted, so one misread picture changes nothing.
class Steady
{
public:
  explicit Steady(Clock::duration hold)
  : hold_(hold) {}

  const std::string & update(const std::string & seen, Clock::time_point now)
  {
    if (now - last_ > hold_ + std::chrono::seconds(1)) {
      value_ = "none";  // the pictures stopped for a while, so start again
      candidate_.clear();
    }
    last_ = now;
    if (seen != candidate_) {
      candidate_ = seen;
      since_ = now;
    }
    if (now - since_ >= hold_) {
      value_ = candidate_;
    }
    return value_;
  }

private:
  Clock::duration hold_;
  Clock::time_point last_{}, since_{};
  std::string candidate_, value_ = "none";
};
}  // namespace

class GestureRecognition : public rclcpp::Node
{
public:
  explicit GestureRecognition(const rclcpp::NodeOptions & options)
  : Node("gesture_recognition", options)
  {
    const auto max_hands = declare_parameter("max_hands", 2);
    const double max_fps = declare_parameter("max_fps", 10.0);
    const double hold_time = declare_parameter("hold_time", 0.5);
    min_confidence_ = declare_parameter("min_confidence", 0.5);
    if (max_hands < 1 || max_hands > 10) {
      throw std::invalid_argument("max_hands must be from 1 to 10");
    }
    if (!(max_fps > 0.0)) {
      throw std::invalid_argument("max_fps must be above 0");
    }
    if (!(hold_time >= 0.0 && hold_time <= 60.0)) {
      throw std::invalid_argument("hold_time must be from 0 to 60");
    }
    if (!(min_confidence_ >= 0.0 && min_confidence_ <= 1.0)) {
      throw std::invalid_argument("min_confidence must be from 0 to 1");
    }
    interval_ = seconds(1.0 / max_fps);
    steady_ = std::make_unique<Steady>(seconds(hold_time));
    recognizer_ = std::make_unique<Recognizer>(
      ament_index_cpp::get_package_share_directory("drone_camera_gesture_recognition") + "/models",
      static_cast<int>(max_hands));

    gesture_publisher_ = create_publisher<String>("~/gesture", 10);
    hands_publisher_ = create_publisher<Detection2DArray>("~/detections", 10);
    image_publisher_ = create_publisher<Image>("~/image", 1);
    // Pictures are too large to arrive whole without the reliable mode.
    image_subscription_ = create_subscription<Image>(
      "/stereo/left/image_raw", rclcpp::QoS(1),
      [this](Image::ConstSharedPtr image) {on_image(image);});
  }

private:
  static Clock::duration seconds(double value)
  {
    return std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(value));
  }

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
    std::vector<Hand> hands;
    try {
      hands = recognizer_->recognize(
        cv_bridge::toCvShare(image, sensor_msgs::image_encodings::BGR8)->image);
    } catch (const std::exception & error) {
      RCLCPP_ERROR_THROTTLE(
        get_logger(), *get_clock(), 10000, "A picture could not be read: %s", error.what());
      return;
    }

    Detection2DArray result;
    result.header = image->header;
    for (auto & hand : hands) {
      if (hand.score < min_confidence_) {
        hand.gesture = "none";
      }
      vision_msgs::msg::Detection2D detection;
      detection.header = image->header;
      detection.results.resize(1);
      detection.results[0].hypothesis.class_id = hand.gesture;
      detection.results[0].hypothesis.score = hand.score;
      const cv::Rect2d box = box_around(hand);
      detection.bbox.center.position.x = box.x + box.width / 2;
      detection.bbox.center.position.y = box.y + box.height / 2;
      detection.bbox.size_x = box.width;
      detection.bbox.size_y = box.height;
      result.detections.push_back(std::move(detection));
    }
    // A hand that makes no gesture, such as one that hangs down, doesn't hide one that does.
    const auto signalling = std::find_if(
      hands.begin(), hands.end(), [](const Hand & hand) {return hand.gesture != "none";});
    // Both are also sent when there is no hand, so a listener can tell that from "not running".
    hands_publisher_->publish(result);
    String gesture;
    gesture.data = steady_->update(signalling == hands.end() ? "none" : signalling->gesture, Clock::now());
    gesture_publisher_->publish(gesture);

    if (image_publisher_->get_subscription_count() > 0) {
      const auto picture = cv_bridge::toCvCopy(image, sensor_msgs::image_encodings::BGR8);
      for (const auto & hand : hands) {
        draw(picture->image, hand);
      }
      image_publisher_->publish(*picture->toImageMsg());
    }
  }

  double min_confidence_ = 0.0;
  Clock::duration interval_{};
  Clock::time_point next_{};
  std::unique_ptr<Recognizer> recognizer_;
  std::unique_ptr<Steady> steady_;
  rclcpp::Publisher<String>::SharedPtr gesture_publisher_;
  rclcpp::Publisher<Detection2DArray>::SharedPtr hands_publisher_;
  rclcpp::Publisher<Image>::SharedPtr image_publisher_;
  rclcpp::Subscription<Image>::SharedPtr image_subscription_;
};
}  // namespace drone_camera

RCLCPP_COMPONENTS_REGISTER_NODE(drone_camera::GestureRecognition)
