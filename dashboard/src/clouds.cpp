#include "clouds.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <optional>
#include <vector>

#include <cv_bridge/cv_bridge.hpp>
#include <sensor_msgs/image_encodings.hpp>
#include <tf2/LinearMath/Transform.h>

using namespace std::chrono_literals;

namespace
{
constexpr size_t kMaxSources = 3;
constexpr auto kUnusedAfter = 4s;

tf2::Transform to_tf(const geometry_msgs::msg::Transform & t)
{
  return tf2::Transform(
    tf2::Quaternion(t.rotation.x, t.rotation.y, t.rotation.z, t.rotation.w),
    tf2::Vector3(t.translation.x, t.translation.y, t.translation.z));
}

template<typename T>
void append(std::string & bytes, T value)
{
  // The browser reads little-endian numbers, which is what the Pi and PCs use.
  bytes.append(reinterpret_cast<const char *>(&value), sizeof(value));
}
}  // namespace

Clouds::Clouds(
  rclcpp::Node & node, tf2_ros::Buffer & tf, const std::string & map_frame, double max_rate,
  int max_points, double max_distance, const std::string & color_namespace)
: node_(node), tf_(tf), map_frame_(map_frame), min_interval_(1.0 / max_rate),
  max_points_(max_points), max_distance_(max_distance), color_namespace_(color_namespace)
{
}

bool Clouds::accept(Source & source)
{
  const auto now = Clock::now();
  if (std::chrono::duration<double>(now - source.last_accepted).count() < min_interval_ * 0.9) {
    return false;
  }
  source.last_accepted = now;
  source.seq = next_seq_++;
  return true;
}

std::shared_ptr<Clouds::Source> Clouds::find_or_create(const std::string & topic, CloudReply & reply)
{
  std::lock_guard lock(mutex_);
  if (const auto found = sources_.find(topic); found != sources_.end()) {
    std::lock_guard source_lock(found->second->mutex);
    found->second->last_asked = Clock::now();
    return found->second;
  }

  reply.status = CloudReply::Status::UnknownTopic;
  const auto topics = node_.get_topic_names_and_types();
  const auto info = topics.find(topic);
  if (info == topics.end()) {
    reply.error = "Nothing is publishing " + topic;
    return nullptr;
  }
  if (sources_.size() >= kMaxSources) {
    reply.error = "Too many 3D views are open. Close one and try again.";
    return nullptr;
  }

  auto source = std::make_shared<Source>();
  source->last_asked = Clock::now();
  std::weak_ptr<Source> weak = source;
  const auto has_type = [&](const char * type) {
      return std::count(info->second.begin(), info->second.end(), type) > 0;
    };
  if (has_type("stereo_msgs/msg/DisparityImage")) {
    source->subscription = node_.create_subscription<stereo_msgs::msg::DisparityImage>(
      topic, matching_qos(node_, topic),
      [this, weak](stereo_msgs::msg::DisparityImage::ConstSharedPtr message) {
        if (const auto target = weak.lock()) {
          std::lock_guard source_lock(target->mutex);
          if (accept(*target)) {
            target->disparity = message;
            target->arrived.notify_all();
          }
        }
      });
    for (const char * name : {"/left/image_rect_color", "/left/image_rect"}) {
      const std::string color_topic = color_namespace_ + name;
      if (node_.count_publishers(color_topic) == 0) {
        continue;
      }
      source->color_subscription = node_.create_subscription<sensor_msgs::msg::Image>(
        color_topic, matching_qos(node_, color_topic),
        [weak](sensor_msgs::msg::Image::ConstSharedPtr message) {
          if (const auto target = weak.lock()) {
            std::lock_guard source_lock(target->mutex);
            target->colors.push_back(message);
            // Depth takes a moment to compute, so its picture is a few back.
            if (target->colors.size() > 8) {
              target->colors.pop_front();
            }
          }
        });
      break;
    }
  } else if (has_type("sensor_msgs/msg/PointCloud2")) {
    source->subscription = node_.create_subscription<sensor_msgs::msg::PointCloud2>(
      topic, matching_qos(node_, topic),
      [this, weak](sensor_msgs::msg::PointCloud2::ConstSharedPtr message) {
        if (const auto target = weak.lock()) {
          std::lock_guard source_lock(target->mutex);
          if (accept(*target)) {
            target->cloud = message;
            target->arrived.notify_all();
          }
        }
      });
  } else {
    reply.error = topic + " has no 3D points";
    return nullptr;
  }
  reply.status = CloudReply::Status::NoNewCloud;
  sources_[topic] = source;
  return source;
}

CloudReply Clouds::get(
  const std::string & topic, uint64_t after, std::pair<double, double> center)
{
  CloudReply reply;
  const auto source = find_or_create(topic, reply);
  if (!source) {
    return reply;
  }

  stereo_msgs::msg::DisparityImage::ConstSharedPtr disparity;
  sensor_msgs::msg::PointCloud2::ConstSharedPtr cloud;
  sensor_msgs::msg::Image::ConstSharedPtr color;
  {
    std::unique_lock lock(source->mutex);
    if (!source->arrived.wait_for(lock, 1s, [&] {return source->seq > after;})) {
      return reply;
    }
    disparity = source->disparity;
    cloud = source->cloud;
    reply.seq = source->seq;
    if (disparity) {
      for (const auto & picture : source->colors) {
        if (picture->header.stamp == disparity->header.stamp) {
          color = picture;
        }
      }
    }
  }

  try {
    auto points = disparity ? from_disparity(*disparity, color, center) : from_cloud(*cloud);
    reply.on_map = to_scene(points, disparity ? disparity->header : cloud->header);

    float largest = 0.001f;
    for (const auto & point : points) {
      largest = std::max({largest, std::abs(point.x), std::abs(point.y), std::abs(point.z)});
    }
    reply.scale = largest / 32767.0;
    reply.points.reserve(points.size() * 8);
    for (const auto & point : points) {
      append(reply.points, static_cast<int16_t>(std::lround(point.x / reply.scale)));
      append(reply.points, static_cast<int16_t>(std::lround(point.y / reply.scale)));
      append(reply.points, static_cast<int16_t>(std::lround(point.z / reply.scale)));
      append(reply.points, static_cast<uint16_t>(
          (point.r >> 3) << 11 | (point.g >> 2) << 5 | point.b >> 3));
    }
    reply.status = CloudReply::Status::Ok;
  } catch (const std::exception & error) {
    reply.status = CloudReply::Status::Failed;
    reply.error = std::string("Cannot show these points: ") + error.what();
  }
  return reply;
}

std::vector<Clouds::Point> Clouds::from_disparity(
  const stereo_msgs::msg::DisparityImage & message,
  const sensor_msgs::msg::Image::ConstSharedPtr & color, std::pair<double, double> center) const
{
  const auto disparity = cv_bridge::toCvCopy(
    message.image, sensor_msgs::image_encodings::TYPE_32FC1)->image;
  cv_bridge::CvImageConstPtr picture;
  if (color && static_cast<int>(color->width) == disparity.cols &&
    static_cast<int>(color->height) == disparity.rows)
  {
    picture = cv_bridge::toCvShare(color, sensor_msgs::image_encodings::BGR8);
  }
  const double cx = center.first > 0.0 ? center.first : disparity.cols / 2.0;
  const double cy = center.second > 0.0 ? center.second : disparity.rows / 2.0;
  const float scale = message.f * message.t;
  // Everything nearer than max_distance and really measured.
  const float lowest = std::max(
    std::max(message.min_disparity, 0.0f), static_cast<float>(scale / max_distance_));

  // The same step across and down gives an even grid of at most max_points.
  const int step = std::max(1, static_cast<int>(
        std::ceil(std::sqrt(static_cast<double>(disparity.total()) / max_points_))));
  std::vector<Point> points;
  points.reserve(max_points_);
  for (int v = step / 2; v < disparity.rows; v += step) {
    const float * row = disparity.ptr<float>(v);
    for (int u = step / 2; u < disparity.cols; u += step) {
      if (!(row[u] > lowest)) {
        continue;
      }
      const float z = scale / row[u];
      Point point{
        static_cast<float>((u - cx) * z / message.f), static_cast<float>((v - cy) * z / message.f), z,
        130, 160, 200};
      if (picture) {
        const auto & bgr = picture->image.at<cv::Vec3b>(v, u);
        point.r = bgr[2];
        point.g = bgr[1];
        point.b = bgr[0];
      }
      points.push_back(point);
    }
  }
  return points;
}

std::vector<Clouds::Point> Clouds::from_cloud(const sensor_msgs::msg::PointCloud2 & message) const
{
  std::optional<uint32_t> x, y, z, rgb;
  for (const auto & field : message.fields) {
    const bool is_float = field.datatype == sensor_msgs::msg::PointField::FLOAT32;
    if (field.name == "x" && is_float) {x = field.offset;}
    if (field.name == "y" && is_float) {y = field.offset;}
    if (field.name == "z" && is_float) {z = field.offset;}
    if (field.name == "rgb" || field.name == "rgba") {rgb = field.offset;}
  }
  const size_t count = static_cast<size_t>(message.width) * message.height;
  const size_t step = message.point_step;
  if (!x || !y || !z || std::max({*x, *y, *z, rgb.value_or(0)}) + 4 > step ||
    message.row_step < message.width * step ||
    message.data.size() < static_cast<size_t>(message.row_step) * message.height)
  {
    throw std::runtime_error("the message has an unknown layout");
  }

  const auto address = [&](size_t i) {
      return message.data.data() + (i / message.width) * message.row_step +
             (i % message.width) * step;
    };
  const auto number = [](const uint8_t * from) {
      float value;
      std::memcpy(&value, from, sizeof(value));
      return value;
    };
  const auto known = [&](const uint8_t * from) {
      return std::isfinite(number(from + *x)) && std::isfinite(number(from + *y)) &&
             std::isfinite(number(from + *z));
    };
  size_t total = 0;
  for (size_t i = 0; i < count; ++i) {
    total += known(address(i));
  }

  // Keep evenly spread points, chosen from the measured ones only.
  std::vector<Point> points;
  points.reserve(std::min(total, max_points_));
  const double every = std::max(1.0, static_cast<double>(total) / max_points_);
  double next = 0.0;
  size_t seen = 0;
  for (size_t i = 0; i < count; ++i) {
    const uint8_t * from = address(i);
    if (!known(from) || seen++ < next) {
      continue;
    }
    next += every;
    Point point{number(from + *x), number(from + *y), number(from + *z), 130, 160, 200};
    if (rgb) {
      point.b = from[*rgb];
      point.g = from[*rgb + 1];
      point.r = from[*rgb + 2];
    }
    points.push_back(point);
  }
  return points;
}

// Moves the points onto the SLAM map, or to the drone's own frame when there is no map.
bool Clouds::to_scene(std::vector<Point> & points, const std_msgs::msg::Header & header) const
{
  tf2::Transform move;
  bool on_map = header.frame_id == map_frame_;
  if (on_map) {
    return true;
  }
  // SLAM reports a position a little after the picture it belongs to, so the exact time may
  // not be known yet. The latest position is close enough then.
  auto when = tf2_ros::fromMsg(header.stamp);
  if (!tf_.canTransform(map_frame_, header.frame_id, when)) {
    when = tf2::TimePointZero;
  }
  if (tf_.canTransform(map_frame_, header.frame_id, when)) {
    move = to_tf(tf_.lookupTransform(map_frame_, header.frame_id, when).transform);
    on_map = true;
  } else if (tf_.canTransform("base_link", header.frame_id, tf2::TimePointZero)) {
    move = to_tf(tf_.lookupTransform("base_link", header.frame_id, tf2::TimePointZero).transform);
  } else {
    // A camera's own frame has x right, y down and z forward.
    move = tf2::Transform(tf2::Quaternion(-0.5, 0.5, -0.5, 0.5));
  }
  for (auto & point : points) {
    const auto moved = move * tf2::Vector3(point.x, point.y, point.z);
    point.x = moved.x();
    point.y = moved.y();
    point.z = moved.z();
  }
  return on_map;
}

void Clouds::drop_unused()
{
  std::lock_guard lock(mutex_);
  for (auto it = sources_.begin(); it != sources_.end(); ) {
    bool unused = false;
    {
      std::lock_guard source_lock(it->second->mutex);
      unused = Clock::now() - it->second->last_asked > kUnusedAfter;
    }
    it = unused ? sources_.erase(it) : std::next(it);
  }
}
