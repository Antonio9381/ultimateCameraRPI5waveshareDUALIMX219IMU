// Reads the depth map and publishes the nearest obstacle in each direction:
//   /obstacles/scan    distance per direction. A number is an obstacle, inf is clear up to
//                      max_range, and nan is unknown. Treat unknown as not safe.
//   /obstacles/points  the same obstacles as 3D points, with their height

#include <cmath>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <stereo_msgs/msg/disparity_image.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include "obstacle_finder.hpp"

using stereo_msgs::msg::DisparityImage;

class ObstacleNode : public rclcpp::Node
{
public:
  explicit ObstacleNode(const rclcpp::NodeOptions & options)
  : Node("obstacle_detection", options), finder_(read_settings()), tf_(get_clock()),
    tf_listener_(tf_, this)
  {
    drone_frame_ = declare_parameter("drone_frame", "base_link");
    scan_publisher_ = create_publisher<sensor_msgs::msg::LaserScan>("/obstacles/scan", 1);
    points_publisher_ = create_publisher<sensor_msgs::msg::PointCloud2>("/obstacles/points", 1);
    info_subscription_ = create_subscription<sensor_msgs::msg::CameraInfo>(
      "/stereo/left/camera_info", rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::CameraInfo::ConstSharedPtr message) {info_ = message;});
    // Reliable, because a depth map is too large to arrive whole without it. Only the newest
    // is kept, so a slow moment doesn't build up a delay.
    depth_subscription_ = create_subscription<DisparityImage>(
      "/stereo/disparity", 1,
      [this](DisparityImage::ConstSharedPtr message) {on_depth(*message);});
  }

private:
  ObstacleSettings read_settings()
  {
    settings_.min_range = declare_parameter("min_range", settings_.min_range);
    settings_.max_range = declare_parameter("max_range", settings_.max_range);
    settings_.sector_degrees = declare_parameter("sector_degrees", settings_.sector_degrees);
    settings_.height_above = declare_parameter("height_above", settings_.height_above);
    settings_.height_below = declare_parameter("height_below", settings_.height_below);
    settings_.min_points =
      static_cast<int>(declare_parameter<int64_t>("min_points", settings_.min_points));
    const auto require = [](bool good, const std::string & rule) {
        if (!good) {
          throw std::invalid_argument("obstacle_detection: " + rule);
        }
      };
    require(settings_.min_range > 0, "min_range must be above 0");
    require(settings_.max_range > settings_.min_range, "max_range must be above min_range");
    require(
      settings_.sector_degrees >= 1 && settings_.sector_degrees <= 45,
      "sector_degrees must be from 1 to 45");
    require(
      settings_.height_above >= 0 && settings_.height_below >= 0 &&
      settings_.height_above + settings_.height_below > 0,
      "height_above and height_below can't be negative, or both 0");
    require(settings_.min_points > 0, "min_points must be above 0");
    return settings_;
  }

  void warn(const std::string & text)
  {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "%s", text.c_str());
  }

  // False when the camera's calibration or its place on the drone isn't known yet.
  bool update_view(const DisparityImage & message)
  {
    if (!info_) {
      warn("Waiting for /stereo/left/camera_info");
      return false;
    }
    CameraView view;
    view.width = message.image.width;
    view.height = message.image.height;
    view.fx = info_->p[0];
    view.fy = info_->p[5];
    view.cx = info_->p[2];
    view.cy = info_->p[6];
    if (static_cast<int>(info_->width) != view.width ||
      static_cast<int>(info_->height) != view.height || view.fx <= 0 || view.fy <= 0)
    {
      warn("The calibration doesn't fit the depth map. Calibrate the cameras again");
      return false;
    }
    try {
      const auto mount =
        tf_.lookupTransform(drone_frame_, message.header.frame_id, tf2::TimePointZero).transform;
      view.mount = tf2::Transform(
        tf2::Quaternion(mount.rotation.x, mount.rotation.y, mount.rotation.z, mount.rotation.w),
        tf2::Vector3(mount.translation.x, mount.translation.y, mount.translation.z));
    } catch (const tf2::TransformException & error) {
      warn(std::string("Waiting for the camera's place on the drone: ") + error.what());
      return false;
    }
    if (!(view == view_)) {
      view_ = view;
      finder_.set_view(view);
    }
    return true;
  }

  void on_depth(const DisparityImage & message)
  {
    const auto & image = message.image;
    if (image.encoding != "32FC1" || image.is_bigendian ||
      image.step < image.width * sizeof(float) ||
      image.data.size() < static_cast<size_t>(image.step) * image.height)
    {
      warn("The depth map has an unexpected format: " + image.encoding);
      return;
    }
    if (!update_view(message)) {
      return;
    }
    DisparityView disparity;
    disparity.data = image.data.data();
    disparity.step = image.step;
    disparity.focal_baseline = static_cast<double>(message.f) * message.t;
    disparity.min_disparity = message.min_disparity;
    const auto & directions = finder_.find(disparity);
    if (directions.empty()) {
      warn("The camera doesn't look level enough to see obstacles at the drone's height");
      return;
    }

    std_msgs::msg::Header header;
    header.stamp = message.header.stamp;  // when the picture was taken
    header.frame_id = drone_frame_;
    publish_scan(header, directions);
    if (points_publisher_->get_subscription_count() > 0) {
      publish_points(header, directions);
    }
  }

  void publish_scan(
    const std_msgs::msg::Header & header, const std::vector<Direction> & directions)
  {
    sensor_msgs::msg::LaserScan scan;
    scan.header = header;
    scan.angle_increment = finder_.sector_angle();
    scan.angle_min = finder_.first_angle();
    scan.angle_max = scan.angle_min + (directions.size() - 1) * scan.angle_increment;
    scan.range_min = settings_.min_range;
    scan.range_max = settings_.max_range;
    for (const auto & direction : directions) {
      switch (direction.state) {
        case Direction::State::Obstacle: scan.ranges.push_back(direction.range); break;
        case Direction::State::Clear:
          scan.ranges.push_back(std::numeric_limits<float>::infinity());
          break;
        case Direction::State::Unknown:
          scan.ranges.push_back(std::numeric_limits<float>::quiet_NaN());
          break;
      }
    }
    scan_publisher_->publish(scan);
  }

  void publish_points(
    const std_msgs::msg::Header & header, const std::vector<Direction> & directions)
  {
    size_t count = 0;
    for (const auto & direction : directions) {
      count += direction.state == Direction::State::Obstacle;
    }
    sensor_msgs::msg::PointCloud2 cloud;
    cloud.header = header;
    sensor_msgs::PointCloud2Modifier modifier(cloud);
    modifier.setPointCloud2FieldsByString(1, "xyz");
    modifier.resize(count);
    sensor_msgs::PointCloud2Iterator<float> place(cloud, "x");
    for (const auto & direction : directions) {
      if (direction.state == Direction::State::Obstacle) {
        place[0] = direction.x;
        place[1] = direction.y;
        place[2] = direction.z;
        ++place;
      }
    }
    points_publisher_->publish(cloud);
  }

  ObstacleSettings settings_;
  ObstacleFinder finder_;
  CameraView view_;
  std::string drone_frame_;
  tf2_ros::Buffer tf_;
  tf2_ros::TransformListener tf_listener_;
  sensor_msgs::msg::CameraInfo::ConstSharedPtr info_;
  rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr scan_publisher_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr points_publisher_;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr info_subscription_;
  rclcpp::Subscription<DisparityImage>::SharedPtr depth_subscription_;
};

RCLCPP_COMPONENTS_REGISTER_NODE(ObstacleNode)
