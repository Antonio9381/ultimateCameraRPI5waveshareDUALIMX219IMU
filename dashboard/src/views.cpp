#include "views.hpp"

#include <algorithm>
#include <cmath>
#include <vector>

#include <cv_bridge/cv_bridge.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <sensor_msgs/image_encodings.hpp>

using namespace std::chrono_literals;
namespace enc = sensor_msgs::image_encodings;

namespace
{
constexpr size_t kMaxViews = 6;
constexpr auto kUnusedAfter = 4s;

double seconds(Clock::duration duration)
{
  return std::chrono::duration<double>(duration).count();
}

// One blue ramp from dark (far) to light (near), so brightness alone shows distance.
cv::Mat make_depth_colors()
{
  const std::vector<cv::Vec3b> stops_bgr = {
    {0x7e, 0x3d, 0x0e}, {0xac, 0x57, 0x17}, {0xcd, 0x70, 0x23}, {0xed, 0x8c, 0x33},
    {0xf1, 0xab, 0x6a}, {0xf7, 0xc8, 0x9d}, {0xfd, 0xe3, 0xcc}};
  cv::Mat colors(1, 256, CV_8UC3);
  for (int i = 0; i < 256; ++i) {
    const double position = i / 255.0 * (stops_bgr.size() - 1);
    const size_t low = std::min(static_cast<size_t>(position), stops_bgr.size() - 2);
    const double mix = position - low;
    for (int c = 0; c < 3; ++c) {
      colors.at<cv::Vec3b>(0, i)[c] = cv::saturate_cast<uchar>(
        stops_bgr[low][c] * (1.0 - mix) + stops_bgr[low + 1][c] * mix);
    }
  }
  return colors;
}

cv::Mat depth_from_disparity(const stereo_msgs::msg::DisparityImage::ConstSharedPtr & message)
{
  const auto disparity = cv_bridge::toCvShare(message->image, message, enc::TYPE_32FC1);
  cv::Mat depth(disparity->image.size(), CV_32FC1, cv::Scalar(0));
  const float scale = message->f * message->t;
  const float lowest = std::max(message->min_disparity, 0.0f);
  for (int y = 0; y < depth.rows; ++y) {
    const float * from = disparity->image.ptr<float>(y);
    float * to = depth.ptr<float>(y);
    for (int x = 0; x < depth.cols; ++x) {
      if (from[x] > lowest) {
        to[x] = scale / from[x];
      }
    }
  }
  return depth;
}

// Middle value of the known distances in a small square, which ignores stray pixels.
std::optional<double> distance_at(const cv::Mat & depth, const cv::Point2d & probe)
{
  if (depth.empty()) {
    return std::nullopt;
  }
  const int cx = std::clamp(static_cast<int>(probe.x * depth.cols), 0, depth.cols - 1);
  const int cy = std::clamp(static_cast<int>(probe.y * depth.rows), 0, depth.rows - 1);
  std::vector<float> known;
  for (int y = std::max(cy - 3, 0); y <= std::min(cy + 3, depth.rows - 1); ++y) {
    for (int x = std::max(cx - 3, 0); x <= std::min(cx + 3, depth.cols - 1); ++x) {
      const float value = depth.at<float>(y, x);
      if (value > 0.0f && std::isfinite(value)) {
        known.push_back(value);
      }
    }
  }
  if (known.size() < 5) {
    return std::nullopt;
  }
  std::nth_element(known.begin(), known.begin() + known.size() / 2, known.end());
  return known[known.size() / 2];
}
}  // namespace

rclcpp::QoS matching_qos(const rclcpp::Node & node, const std::string & topic)
{
  auto qos = rclcpp::QoS(1).best_effort();
  const auto publishers = node.get_publishers_info_by_topic(topic);
  if (!publishers.empty()) {
    const auto & offered = publishers.front().qos_profile();
    if (offered.reliability() == rclcpp::ReliabilityPolicy::Reliable) {
      qos.reliable();
    }
    if (offered.durability() == rclcpp::DurabilityPolicy::TransientLocal) {
      qos.transient_local();
    }
  }
  return qos;
}

void RateMeter::tick()
{
  arrivals_.push_back(Clock::now());
  while (arrivals_.size() > 30) {
    arrivals_.pop_front();
  }
}

double RateMeter::hz() const
{
  if (arrivals_.size() < 2 || Clock::now() - arrivals_.back() > 2s) {
    return 0.0;
  }
  const double span = seconds(arrivals_.back() - arrivals_.front());
  return span > 0.0 ? (arrivals_.size() - 1) / span : 0.0;
}

std::optional<double> RateMeter::age() const
{
  if (arrivals_.empty()) {
    return std::nullopt;
  }
  return seconds(Clock::now() - arrivals_.back());
}

Views::Views(
  rclcpp::Node & node, double max_fps, int jpeg_quality, double depth_near, double depth_far)
: node_(node), min_interval_(1.0 / max_fps), jpeg_quality_(jpeg_quality),
  depth_near_(depth_near), depth_far_(depth_far), depth_colors_(make_depth_colors())
{
}

bool Views::accept(View & view)
{
  view.rate.tick();
  const auto now = Clock::now();
  // The small allowance stops a 10 fps camera from losing every other picture at a limit of 10.
  if (seconds(now - view.last_accepted) < min_interval_ * 0.9) {
    return false;
  }
  view.last_accepted = now;
  view.seq = next_seq_++;
  return true;
}

std::shared_ptr<Views::View> Views::find_or_create(const std::string & topic, FrameReply & reply)
{
  std::lock_guard lock(mutex_);
  if (const auto found = views_.find(topic); found != views_.end()) {
    std::lock_guard view_lock(found->second->mutex);
    found->second->last_asked = Clock::now();
    return found->second;
  }

  // Only topics that already exist, so a request cannot make up new ones.
  const auto topics = node_.get_topic_names_and_types();
  const auto info = topics.find(topic);
  if (info == topics.end()) {
    reply.status = FrameReply::Status::UnknownTopic;
    reply.error = "Nothing is publishing " + topic;
    return nullptr;
  }
  if (views_.size() >= kMaxViews) {
    reply.status = FrameReply::Status::TooManyViews;
    reply.error = "Too many views are open. Close one and try again.";
    return nullptr;
  }

  auto view = std::make_shared<View>();
  view->last_asked = Clock::now();
  std::weak_ptr<View> weak = view;
  const auto qos = matching_qos(node_, topic);
  for (const auto & type : info->second) {
    if (type == "sensor_msgs/msg/Image") {
      view->subscription = node_.create_subscription<sensor_msgs::msg::Image>(
        topic, qos, [this, weak](sensor_msgs::msg::Image::ConstSharedPtr message) {
          if (const auto target = weak.lock()) {
            std::lock_guard view_lock(target->mutex);
            if (accept(*target)) {
              target->image = message;
              target->arrived.notify_all();
            }
          }
        });
    } else if (type == "stereo_msgs/msg/DisparityImage") {
      view->subscription = node_.create_subscription<stereo_msgs::msg::DisparityImage>(
        topic, qos, [this, weak](stereo_msgs::msg::DisparityImage::ConstSharedPtr message) {
          if (const auto target = weak.lock()) {
            std::lock_guard view_lock(target->mutex);
            if (accept(*target)) {
              target->disparity = message;
              target->arrived.notify_all();
            }
          }
        });
    }
    if (view->subscription) {
      views_[topic] = view;
      return view;
    }
  }
  reply.status = FrameReply::Status::UnknownTopic;
  reply.error = topic + " is not a picture topic";
  return nullptr;
}

FrameReply Views::get(const FrameRequest & request)
{
  FrameReply reply;
  const auto view = find_or_create(request.topic, reply);
  if (!view) {
    return reply;
  }

  sensor_msgs::msg::Image::ConstSharedPtr image;
  stereo_msgs::msg::DisparityImage::ConstSharedPtr disparity;
  uint64_t seq = 0;
  {
    std::unique_lock lock(view->mutex);
    if (!view->arrived.wait_for(lock, 1s, [&] {return view->seq > request.after;})) {
      return reply;
    }
    image = view->image;
    disparity = view->disparity;
    seq = view->seq;
    reply.fps = view->rate.hz();
  }

  std::lock_guard lock(view->encode_mutex);
  if (view->encoded_seq < seq) {
    encode(*view, image, disparity);
    view->encoded_seq = seq;
  }
  reply.seq = view->encoded_seq;
  if (!view->error.empty()) {
    reply.status = FrameReply::Status::Failed;
    reply.error = view->error;
    return reply;
  }
  reply.status = FrameReply::Status::Ok;
  reply.jpeg = view->jpeg;
  reply.is_depth = !view->depth.empty();
  if (request.probe) {
    reply.distance = distance_at(view->depth, *request.probe);
  }
  return reply;
}

void Views::encode(
  View & view, const sensor_msgs::msg::Image::ConstSharedPtr & image,
  const stereo_msgs::msg::DisparityImage::ConstSharedPtr & disparity)
{
  view.error.clear();
  view.depth.release();
  try {
    cv::Mat picture;
    cv_bridge::CvImageConstPtr shared;
    if (disparity) {
      view.depth = depth_from_disparity(disparity);
    } else if (image->encoding == enc::TYPE_32FC1) {
      view.depth = cv_bridge::toCvCopy(image)->image;
    } else if (image->encoding == enc::TYPE_16UC1) {
      cv_bridge::toCvShare(image)->image.convertTo(view.depth, CV_32FC1, 0.001);
    } else {
      shared = cv_bridge::toCvShare(image, enc::BGR8);
      picture = shared->image;
    }
    if (!view.depth.empty()) {
      picture = color_depth(view.depth);
    }
    std::vector<uchar> buffer;
    if (!cv::imencode(".jpg", picture, buffer, {cv::IMWRITE_JPEG_QUALITY, jpeg_quality_})) {
      throw std::runtime_error("the picture could not be encoded");
    }
    view.jpeg.assign(buffer.begin(), buffer.end());
  } catch (const std::exception & error) {
    view.error = std::string("Cannot show this picture: ") + error.what();
  }
}

cv::Mat Views::color_depth(const cv::Mat & depth) const
{
  // Every doubling of distance gets the same number of shades, so near things stand out
  // without hiding the far ones.
  const float far = std::log(depth_far_);
  const float scale = 255.0 / std::log(depth_far_ / depth_near_);
  const cv::Vec3b unknown(0x38, 0x38, 0x38);
  const cv::Vec3b * colors = depth_colors_.ptr<cv::Vec3b>(0);
  cv::Mat picture(depth.size(), CV_8UC3);
  for (int y = 0; y < depth.rows; ++y) {
    const float * from = depth.ptr<float>(y);
    cv::Vec3b * to = picture.ptr<cv::Vec3b>(y);
    for (int x = 0; x < depth.cols; ++x) {
      const float metres = from[x];
      to[x] = metres > 0.0f && std::isfinite(metres) ?
        colors[cv::saturate_cast<uchar>((far - std::log(metres)) * scale)] : unknown;
    }
  }
  return picture;
}

void Views::drop_unused()
{
  std::lock_guard lock(mutex_);
  for (auto it = views_.begin(); it != views_.end(); ) {
    bool unused = false;
    {
      std::lock_guard view_lock(it->second->mutex);
      unused = Clock::now() - it->second->last_asked > kUnusedAfter;
    }
    it = unused ? views_.erase(it) : std::next(it);
  }
}

std::map<std::string, double> Views::rates()
{
  std::lock_guard lock(mutex_);
  std::map<std::string, double> rates;
  for (const auto & [topic, view] : views_) {
    std::lock_guard view_lock(view->mutex);
    rates[topic] = view->rate.hz();
  }
  return rates;
}
