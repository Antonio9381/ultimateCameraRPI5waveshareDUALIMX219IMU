#pragma once

#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include <nav_msgs/msg/occupancy_grid.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nlohmann/json.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tf2_ros/buffer.h>

#include "views.hpp"

struct MapReply
{
  bool ok = false;
  std::string png;
  uint64_t seq = 0;
  double resolution = 0.0;   // metres per pixel
  double left = 0.0;         // map position of the picture's left edge
  double top = 0.0;          // map position of the picture's top edge
};

// Follows the drone's position and the map that SLAM builds.
class Slam
{
public:
  Slam(
    rclcpp::Node & node, tf2_ros::Buffer & tf, const std::string & odom_topic, const std::string & map_topic,
    const std::string & map_frame);

  // Null until a position has arrived.
  nlohmann::ordered_json state();

  // Points of the path from index "after". The epoch changes when old points were replaced,
  // and the browser then has to ask again from 0.
  nlohmann::ordered_json path(uint64_t epoch, size_t after);

  // The newest map if it is newer than "after". Subscribes on first use, because building
  // the map picture costs the SLAM node some work.
  MapReply map(uint64_t after);

  void drop_unused();

private:
  struct Point {float x, y, z;};

  void on_odometry(const nav_msgs::msg::Odometry & message);

  rclcpp::Node & node_;
  std::string map_topic_;
  std::string map_frame_;
  tf2_ros::Buffer & tf_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odometry_;

  std::mutex mutex_;
  RateMeter rate_;
  bool tracking_ = false;
  std::string frame_;
  Point position_{0, 0, 0};
  double yaw_ = 0.0;
  double distance_ = 0.0;
  uint64_t epoch_ = 1;
  std::vector<Point> path_;

  std::mutex map_mutex_;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_subscription_;
  nav_msgs::msg::OccupancyGrid::ConstSharedPtr map_message_;
  uint64_t map_seq_ = 0;
  Clock::time_point map_last_asked_;
};
