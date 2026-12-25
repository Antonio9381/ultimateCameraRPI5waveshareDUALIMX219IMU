// Follows the chosen objects from picture to picture, and picks one of them as the target.

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <deque>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <cv_bridge/cv_bridge.hpp>
#include <opencv2/calib3d.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <sensor_msgs/image_encodings.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <stereo_msgs/msg/disparity_image.hpp>
#include <vision_msgs/msg/detection2_d_array.hpp>

#include "draw.hpp"
#include "labels.hpp"
#include "tracker.hpp"

using sensor_msgs::msg::CameraInfo;
using sensor_msgs::msg::Image;
using stereo_msgs::msg::DisparityImage;
using vision_msgs::msg::Detection2D;
using vision_msgs::msg::Detection2DArray;

namespace drone_camera
{
namespace
{
constexpr double kOldestDepth = 0.2;  // seconds between the picture and the depth used for it
constexpr size_t kPicturesKept = 10;
constexpr double kUnknown = std::numeric_limits<double>::quiet_NaN();

double seconds(const std_msgs::msg::Header & header)
{
  return rclcpp::Time(header.stamp).seconds();
}

// Where an object is, from the depth in the middle of its box. NaN when it can't be measured.
cv::Vec3d locate(const cv::Rect2f & box, const DisparityImage & depth, const CameraInfo & info)
{
  const cv::Vec3d unknown(kUnknown, kUnknown, kUnknown);
  const auto & image = depth.image;
  if (info.k[0] <= 0 || info.p[0] <= 0 || image.encoding != "32FC1" || image.is_bigendian ||
    image.width != info.width || image.height != info.height ||
    image.step < image.width * sizeof(float) || image.data.size() < image.step * image.height)
  {
    return unknown;
  }
  // The depth map belongs to the straightened picture, so move the box there first.
  const cv::Rect2f middle(
    box.x + box.width / 4, box.y + box.height / 4, box.width / 2, box.height / 2);
  std::vector<cv::Point2d> corners{middle.tl(), middle.br()};
  cv::undistortPoints(
    corners, corners, cv::Matx33d(info.k.data()), info.d, cv::Matx33d(info.r.data()),
    cv::Matx34d(info.p.data()));
  const cv::Mat disparity(
    image.height, image.width, CV_32F, const_cast<uint8_t *>(image.data.data()), image.step);
  const cv::Rect area = cv::Rect(
    cv::Point(cvFloor(corners[0].x), cvFloor(corners[0].y)),
    cv::Point(cvCeil(corners[1].x), cvCeil(corners[1].y))) &
    cv::Rect(0, 0, disparity.cols, disparity.rows);

  std::vector<float> values;
  for (int y = area.y; y < area.br().y; ++y) {
    const float * row = disparity.ptr<float>(y);
    for (int x = area.x; x < area.br().x; ++x) {
      // Spots without a match are marked with a value below the smallest one searched.
      if (std::isfinite(row[x]) && row[x] > 0 && row[x] >= depth.min_disparity) {
        values.push_back(row[x]);
      }
    }
  }
  // Too few matches say more about the background than about the object.
  if (values.size() < 10 || values.size() * 10 < static_cast<size_t>(area.area())) {
    return unknown;
  }
  std::nth_element(values.begin(), values.begin() + values.size() / 2, values.end());
  const double z = std::abs(depth.f * depth.t) / values[values.size() / 2];
  const cv::Point2d centre = (corners[0] + corners[1]) / 2;
  return {(centre.x - info.p[2]) / info.p[0] * z, (centre.y - info.p[6]) / info.p[5] * z, z};
}
}  // namespace

class ObjectTracking : public rclcpp::Node
{
public:
  explicit ObjectTracking(const rclcpp::NodeOptions & options)
  : Node("object_tracking", options)
  {
    objects_ = parse_objects(declare_parameter("objects", "person"));
    const double lost_time = declare_parameter("lost_time", 1.0);
    if (!(lost_time >= 0.0)) {
      throw std::invalid_argument("lost_time must be 0 or more");
    }
    tracker_ = std::make_unique<Tracker>(lost_time);

    tracks_publisher_ = create_publisher<Detection2DArray>("~/tracks", 10);
    target_publisher_ = create_publisher<Detection2DArray>("~/target", 10);
    image_publisher_ = create_publisher<Image>("~/image", 1);
    const rclcpp::QoS newest_only(1);
    info_subscription_ = create_subscription<CameraInfo>(
      "/stereo/left/camera_info", newest_only,
      [this](CameraInfo::ConstSharedPtr info) {info_ = std::move(info);});
    // Nothing arrives here unless the depth feature is on.
    depth_subscription_ = create_subscription<DisparityImage>(
      "/stereo/disparity", newest_only, [this](DisparityImage::ConstSharedPtr depth) {
        depths_.push_back(std::move(depth));
        if (depths_.size() > 4) {
          depths_.pop_front();
        }
      });
    detections_subscription_ = create_subscription<Detection2DArray>(
      "/image_recognition/detections", newest_only,
      [this](Detection2DArray::ConstSharedPtr message) {on_detections(*message);});
  }

private:
  void on_detections(const Detection2DArray & message)
  {
    std::vector<Observation> observations;
    for (const auto & detection : message.detections) {
      if (detection.results.empty()) {
        continue;
      }
      const auto & what = detection.results[0].hypothesis;
      if (!objects_.empty() &&
        std::find(objects_.begin(), objects_.end(), what.class_id) == objects_.end())
      {
        continue;
      }
      const auto & box = detection.bbox;
      observations.push_back(
        {cv::Rect2f(
            static_cast<float>(box.center.position.x - box.size_x / 2),
            static_cast<float>(box.center.position.y - box.size_y / 2),
            static_cast<float>(box.size_x), static_cast<float>(box.size_y)),
          what.class_id, static_cast<float>(what.score)});
    }
    tracker_->update(observations, seconds(message.header));
    choose_target();

    Detection2DArray tracks, target;
    tracks.header = target.header = message.header;
    const auto depth = depth_at(seconds(message.header));
    for (const auto & track : tracker_->tracks()) {
      if (track.id == 0 || !track.seen_now) {
        continue;
      }
      tracks.detections.push_back(to_message(track, message.header, depth.get()));
      if (track.id == target_) {
        target.detections.push_back(tracks.detections.back());
      }
    }
    // Also sent when empty, so a listener can tell "not in view" from "not running".
    tracks_publisher_->publish(tracks);
    target_publisher_->publish(target);
    show(tracks);
  }

  // Keep the same target until it is lost for good, then take the one that looks biggest.
  void choose_target()
  {
    const Track * best = nullptr;
    for (const auto & track : tracker_->tracks()) {
      if (track.id == 0) {
        continue;
      }
      if (track.id == target_) {
        return;
      }
      if (track.seen_now && (!best || track.width * track.height > best->width * best->height)) {
        best = &track;
      }
    }
    target_ = best ? best->id : 0;
  }

  DisparityImage::ConstSharedPtr depth_at(double time) const
  {
    DisparityImage::ConstSharedPtr closest;
    double smallest = kOldestDepth;
    for (const auto & depth : depths_) {
      const double gap = std::abs(seconds(depth->header) - time);
      if (gap <= smallest) {
        smallest = gap;
        closest = depth;
      }
    }
    return closest;
  }

  Detection2D to_message(
    const Track & track, const std_msgs::msg::Header & header, const DisparityImage * depth) const
  {
    Detection2D message;
    message.header = header;
    message.id = std::to_string(track.id);
    message.bbox.center.position.x = track.x.position;
    message.bbox.center.position.y = track.y.position;
    message.bbox.size_x = track.width;
    message.bbox.size_y = track.height;
    message.results.resize(1);
    message.results[0].hypothesis.class_id = track.name;
    message.results[0].hypothesis.score = track.score;
    const cv::Vec3d position = depth && info_ ?
      locate(track.box(), *depth, *info_) : cv::Vec3d(kUnknown, kUnknown, kUnknown);
    auto & pose = message.results[0].pose.pose;
    pose.position.x = position[0];
    pose.position.y = position[1];
    pose.position.z = position[2];
    return message;
  }

  // Draws the tracks. Pictures are only received while somebody is looking.
  void show(const Detection2DArray & tracks)
  {
    if (image_publisher_->get_subscription_count() == 0) {
      image_subscription_.reset();
      images_.clear();
      return;
    }
    if (!image_subscription_) {
      image_subscription_ = create_subscription<Image>(
        "/stereo/left/image_raw", rclcpp::QoS(1), [this](Image::ConstSharedPtr image) {
          images_.push_back(std::move(image));
          if (images_.size() > kPicturesKept) {
            images_.pop_front();
          }
        });
      return;
    }
    const auto image = std::find_if(
      images_.begin(), images_.end(), [&](const auto & candidate) {
        return candidate->header.stamp == tracks.header.stamp;
      });
    if (image == images_.end()) {
      return;
    }
    cv_bridge::CvImagePtr picture;
    try {
      picture = cv_bridge::toCvCopy(*image, sensor_msgs::image_encodings::BGR8);
    } catch (const cv_bridge::Exception & error) {
      RCLCPP_ERROR_THROTTLE(
        get_logger(), *get_clock(), 10000, "A picture could not be shown: %s", error.what());
      return;
    }
    for (const auto & track : tracks.detections) {
      const bool is_target = track.id == std::to_string(target_);
      std::string label = track.results[0].hypothesis.class_id + " " + track.id;
      const auto & position = track.results[0].pose.pose.position;
      if (std::isfinite(position.z)) {
        char distance[24];
        std::snprintf(
          distance, sizeof(distance), "  %.1f m",
          std::hypot(position.x, position.y, position.z));
        label += distance;
      }
      const auto & box = track.bbox;
      draw_box(
        picture->image,
        cv::Rect2d(
          box.center.position.x - box.size_x / 2, box.center.position.y - box.size_y / 2,
          box.size_x, box.size_y),
        label, is_target ? cv::Scalar(40, 140, 255) : cv::Scalar(80, 220, 60), is_target ? 3 : 1);
    }
    image_publisher_->publish(*picture->toImageMsg());
  }

  std::vector<std::string> objects_;  // empty means all
  std::unique_ptr<Tracker> tracker_;
  int target_ = 0;
  CameraInfo::ConstSharedPtr info_;
  std::deque<DisparityImage::ConstSharedPtr> depths_;
  std::deque<Image::ConstSharedPtr> images_;
  rclcpp::Publisher<Detection2DArray>::SharedPtr tracks_publisher_;
  rclcpp::Publisher<Detection2DArray>::SharedPtr target_publisher_;
  rclcpp::Publisher<Image>::SharedPtr image_publisher_;
  rclcpp::Subscription<CameraInfo>::SharedPtr info_subscription_;
  rclcpp::Subscription<DisparityImage>::SharedPtr depth_subscription_;
  rclcpp::Subscription<Detection2DArray>::SharedPtr detections_subscription_;
  rclcpp::Subscription<Image>::SharedPtr image_subscription_;
};
}  // namespace drone_camera

RCLCPP_COMPONENTS_REGISTER_NODE(drone_camera::ObjectTracking)
