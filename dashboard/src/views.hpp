#pragma once

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <deque>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <string>

#include <opencv2/core.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <stereo_msgs/msg/disparity_image.hpp>

using Clock = std::chrono::steady_clock;

// Counts how often something arrives.
class RateMeter
{
public:
  void tick();
  double hz() const;                  // 0 when nothing arrived in the last two seconds
  std::optional<double> age() const;  // seconds since the last arrival

private:
  std::deque<Clock::time_point> arrivals_;
};

// Settings that work with whatever a topic's publisher offers. Pictures are too large to
// arrive whole without the reliable mode, so it is used where it is offered. Maps are often
// sent once and kept for late listeners, and the kept copy only arrives when asked for.
rclcpp::QoS matching_qos(const rclcpp::Node & node, const std::string & topic);

struct FrameRequest
{
  std::string topic;
  uint64_t after = 0;                       // the last picture the browser already has
  std::optional<cv::Point2d> probe;         // where to measure distance, 0 to 1 in x and y
};

struct FrameReply
{
  enum class Status {Ok, NoNewFrame, UnknownTopic, TooManyViews, Failed};
  Status status = Status::NoNewFrame;
  std::string error;
  std::string jpeg;
  uint64_t seq = 0;
  double fps = 0.0;                         // rate on the drone, not in the browser
  bool is_depth = false;
  std::optional<double> distance;           // metres at the probe
};

// Pictures for the browser. A topic is only subscribed to while someone is looking at it,
// so the dashboard costs almost nothing when no page is open. The depth node also stops
// computing when nobody subscribes to it.
class Views
{
public:
  Views(rclcpp::Node & node, double max_fps, int jpeg_quality, double depth_near, double depth_far);

  // Waits up to a second for a picture newer than request.after.
  FrameReply get(const FrameRequest & request);

  // Unsubscribes from topics nobody has asked for lately.
  void drop_unused();

  // Rate of each topic being watched.
  std::map<std::string, double> rates();

private:
  struct View
  {
    std::mutex mutex;
    std::condition_variable arrived;
    rclcpp::SubscriptionBase::SharedPtr subscription;
    sensor_msgs::msg::Image::ConstSharedPtr image;
    stereo_msgs::msg::DisparityImage::ConstSharedPtr disparity;
    uint64_t seq = 0;
    RateMeter rate;
    Clock::time_point last_accepted;
    Clock::time_point last_asked;

    // The encoded picture is shared by every browser watching the topic.
    std::mutex encode_mutex;
    uint64_t encoded_seq = 0;
    std::string jpeg;
    std::string error;
    cv::Mat depth;                          // metres, 0 where unknown
  };

  std::shared_ptr<View> find_or_create(const std::string & topic, FrameReply & reply);
  bool accept(View & view);
  void encode(View & view, const sensor_msgs::msg::Image::ConstSharedPtr & image,
    const stereo_msgs::msg::DisparityImage::ConstSharedPtr & disparity);
  cv::Mat color_depth(const cv::Mat & depth) const;

  rclcpp::Node & node_;
  double min_interval_;
  int jpeg_quality_;
  double depth_near_;
  double depth_far_;
  cv::Mat depth_colors_;
  // Picture numbers never repeat, even when a topic is dropped and opened again.
  std::atomic<uint64_t> next_seq_{1};
  std::mutex mutex_;
  std::map<std::string, std::shared_ptr<View>> views_;
};
