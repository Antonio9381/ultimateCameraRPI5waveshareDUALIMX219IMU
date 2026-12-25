#include "slam.hpp"

#include <cmath>

#include <opencv2/imgcodecs.hpp>

using namespace std::chrono_literals;

namespace
{
constexpr double kPathStep = 0.02;        // metres between saved points
constexpr size_t kMaxPathPoints = 5000;
constexpr double kLostCovariance = 9999;  // RTAB-Map reports this when it has lost its position

double yaw_of(const geometry_msgs::msg::Quaternion & q)
{
  return std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
}
}  // namespace

Slam::Slam(
  rclcpp::Node & node, tf2_ros::Buffer & tf, const std::string & odom_topic, const std::string & map_topic,
  const std::string & map_frame)
: node_(node), map_topic_(map_topic), map_frame_(map_frame), tf_(tf)
{
  odometry_ = node.create_subscription<nav_msgs::msg::Odometry>(
    odom_topic, rclcpp::SensorDataQoS().keep_last(1),
    [this](nav_msgs::msg::Odometry::ConstSharedPtr message) {on_odometry(*message);});
}

void Slam::on_odometry(const nav_msgs::msg::Odometry & message)
{
  std::lock_guard lock(mutex_);
  rate_.tick();
  tracking_ = message.pose.covariance[0] < kLostCovariance;
  if (!tracking_) {
    return;
  }

  std::string frame = message.header.frame_id;
  auto place = message.pose.pose.position;
  auto turn = message.pose.pose.orientation;
  try {
    // SLAM corrects drift in the map frame, so use it when it is there.
    const auto corrected =
      tf_.lookupTransform(map_frame_, message.child_frame_id, tf2::TimePointZero);
    frame = map_frame_;
    place.x = corrected.transform.translation.x;
    place.y = corrected.transform.translation.y;
    place.z = corrected.transform.translation.z;
    turn = corrected.transform.rotation;
  } catch (const tf2::TransformException &) {
    // Odometry without a map. Its own position is the best there is.
  }

  if (frame != frame_) {
    frame_ = frame;
    path_.clear();
    distance_ = 0.0;
    ++epoch_;
  }
  position_ = {
    static_cast<float>(place.x), static_cast<float>(place.y), static_cast<float>(place.z)};
  yaw_ = yaw_of(turn);
  const double moved = path_.empty() ? 0.0 : std::hypot(
    position_.x - path_.back().x, position_.y - path_.back().y, position_.z - path_.back().z);
  if (!path_.empty() && moved < kPathStep) {
    return;
  }
  distance_ += moved;
  path_.push_back(position_);
  if (path_.size() > kMaxPathPoints) {
    // Keep the whole flight at half the detail.
    std::vector<Point> thinned;
    for (size_t i = 0; i < path_.size(); i += 2) {
      thinned.push_back(path_[i]);
    }
    path_ = std::move(thinned);
    ++epoch_;
  }
}

nlohmann::ordered_json Slam::state()
{
  std::lock_guard lock(mutex_);
  if (path_.empty() && !rate_.age()) {
    return nullptr;
  }
  return {
    {"fps", rate_.hz()}, {"age", rate_.age().value_or(0.0)}, {"tracking", tracking_},
    {"x", position_.x}, {"y", position_.y}, {"z", position_.z}, {"yaw", yaw_},
    {"distance", distance_}, {"corrected", frame_ == map_frame_}};
}

nlohmann::ordered_json Slam::path(uint64_t epoch, size_t after)
{
  std::lock_guard lock(mutex_);
  const size_t first = epoch == epoch_ ? std::min(after, path_.size()) : 0;
  auto points = nlohmann::ordered_json::array();
  for (size_t i = first; i < path_.size(); ++i) {
    points.push_back({
      std::round(path_[i].x * 100.0) / 100.0, std::round(path_[i].y * 100.0) / 100.0,
      std::round(path_[i].z * 100.0) / 100.0});
  }
  return {{"epoch", epoch_}, {"first", first}, {"points", points}};
}

MapReply Slam::map(uint64_t after)
{
  nav_msgs::msg::OccupancyGrid::ConstSharedPtr message;
  MapReply reply;
  {
    std::lock_guard lock(map_mutex_);
    map_last_asked_ = Clock::now();
    if (!map_subscription_) {
      if (node_.count_publishers(map_topic_) == 0) {
        return reply;
      }
      map_subscription_ = node_.create_subscription<nav_msgs::msg::OccupancyGrid>(
        map_topic_, matching_qos(node_, map_topic_),
        [this](nav_msgs::msg::OccupancyGrid::ConstSharedPtr grid) {
          std::lock_guard map_lock(map_mutex_);
          map_message_ = grid;
          ++map_seq_;
        });
    }
    if (!map_message_ || map_seq_ <= after) {
      return reply;
    }
    message = map_message_;
    reply.seq = map_seq_;
  }

  const int width = message->info.width;
  const int height = message->info.height;
  if (width == 0 || height == 0 ||
    message->data.size() != static_cast<size_t>(width) * static_cast<size_t>(height))
  {
    return reply;
  }
  // Transparent where unknown, so the page's own background shows through.
  cv::Mat picture(height, width, CV_8UC4, cv::Scalar(0, 0, 0, 0));
  for (int y = 0; y < height; ++y) {
    const int8_t * from = message->data.data() + static_cast<size_t>(y) * width;
    cv::Vec4b * to = picture.ptr<cv::Vec4b>(height - 1 - y);  // the map's y axis points up
    for (int x = 0; x < width; ++x) {
      if (from[x] >= 50) {
        to[x] = {128, 128, 128, 255};
      } else if (from[x] >= 0) {
        to[x] = {128, 128, 128, 45};
      }
    }
  }
  std::vector<uchar> buffer;
  if (!cv::imencode(".png", picture, buffer, {cv::IMWRITE_PNG_COMPRESSION, 1})) {
    return reply;
  }
  reply.png.assign(buffer.begin(), buffer.end());
  reply.resolution = message->info.resolution;
  reply.left = message->info.origin.position.x;
  reply.top = message->info.origin.position.y + height * reply.resolution;
  reply.ok = true;
  return reply;
}

void Slam::drop_unused()
{
  std::lock_guard lock(map_mutex_);
  if (map_subscription_ && Clock::now() - map_last_asked_ > 10s) {
    map_subscription_.reset();
    map_message_.reset();
  }
}
