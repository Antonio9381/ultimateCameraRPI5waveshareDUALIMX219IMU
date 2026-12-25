#pragma once

#include <atomic>
#include <condition_variable>
#include <deque>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <utility>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <stereo_msgs/msg/disparity_image.hpp>
#include <tf2_ros/buffer.h>

#include "views.hpp"

struct CloudReply
{
  enum class Status {Ok, NoNewCloud, UnknownTopic, Failed};
  Status status = Status::NoNewCloud;
  std::string error;
  // 8 bytes per point: x, y, z as int16 (multiply by scale for metres), then the colour as
  // RGB565. x is forward, y is left and z is up.
  std::string points;
  uint64_t seq = 0;
  double scale = 1.0;
  bool on_map = false;     // true: positions on the SLAM map, false: relative to the drone
};

// Thinned 3D points for the browser. As with pictures, a topic is only subscribed to while
// someone is looking at it.
//
// The live cloud is worked out here from the depth map. That is far lighter than subscribing
// to stereo_image_proc's own cloud, which has every pixel and is about eight times larger.
class Clouds
{
public:
  Clouds(
    rclcpp::Node & node, tf2_ros::Buffer & tf, const std::string & map_frame, double max_rate,
    int max_points, double max_distance, const std::string & color_namespace);

  // Waits up to a second for a cloud newer than "after". center is the optical centre of the
  // left camera in pixels, needed to turn a depth map into points.
  CloudReply get(const std::string & topic, uint64_t after, std::pair<double, double> center);

  void drop_unused();

private:
  struct Source
  {
    std::mutex mutex;
    std::condition_variable arrived;
    rclcpp::SubscriptionBase::SharedPtr subscription;
    rclcpp::SubscriptionBase::SharedPtr color_subscription;
    stereo_msgs::msg::DisparityImage::ConstSharedPtr disparity;
    sensor_msgs::msg::PointCloud2::ConstSharedPtr cloud;
    std::deque<sensor_msgs::msg::Image::ConstSharedPtr> colors;
    uint64_t seq = 0;
    Clock::time_point last_accepted;
    Clock::time_point last_asked;
  };
  struct Point {float x, y, z; uint8_t r, g, b;};

  std::shared_ptr<Source> find_or_create(const std::string & topic, CloudReply & reply);
  bool accept(Source & source);
  std::vector<Point> from_disparity(
    const stereo_msgs::msg::DisparityImage & message, const sensor_msgs::msg::Image::ConstSharedPtr & color,
    std::pair<double, double> center) const;
  std::vector<Point> from_cloud(const sensor_msgs::msg::PointCloud2 & message) const;
  bool to_scene(std::vector<Point> & points, const std_msgs::msg::Header & header) const;

  rclcpp::Node & node_;
  tf2_ros::Buffer & tf_;
  std::string map_frame_;
  double min_interval_;
  size_t max_points_;
  double max_distance_;
  std::string color_namespace_;
  std::atomic<uint64_t> next_seq_{1};
  std::mutex mutex_;
  std::map<std::string, std::shared_ptr<Source>> sources_;
};
