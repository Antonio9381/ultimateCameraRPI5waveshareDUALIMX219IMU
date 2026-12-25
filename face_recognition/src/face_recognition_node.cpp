// Finds faces in the left camera's picture and names the people the owner has enrolled.

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <cv_bridge/cv_bridge.hpp>
#include <opencv2/imgproc.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <sensor_msgs/image_encodings.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <vision_msgs/msg/detection2_d_array.hpp>

#include "face_models.hpp"
#include "face_tracks.hpp"
#include "known_people.hpp"

using sensor_msgs::msg::Image;
using vision_msgs::msg::Detection2DArray;

namespace drone_camera
{
namespace
{
// Leaves two of the Pi's four cores to the rest of the drone.
constexpr int kThreads = 2;

void draw(cv::Mat & picture, const cv::Rect2f & box, const Identity & identity)
{
  const bool known = !identity.name.empty();
  const cv::Scalar colour = known ? cv::Scalar(80, 220, 60) : cv::Scalar(40, 160, 255);
  cv::rectangle(picture, box, colour, 2, cv::LINE_AA);
  std::string label = known ? identity.name : "unknown";
  for (char & c : label) {
    c = c >= ' ' && c <= '~' ? c : '?';  // the font has no other letters
  }
  char score[16];
  std::snprintf(score, sizeof(score), " %.2f", identity.score);
  label += score;
  const cv::Point at(
    std::max(static_cast<int>(box.x), 2),
    static_cast<int>(box.y > 24 ? box.y - 8 : box.y + box.height + 20));
  cv::putText(picture, label, at, cv::FONT_HERSHEY_SIMPLEX, 0.55, {0, 0, 0}, 4, cv::LINE_AA);
  cv::putText(picture, label, at, cv::FONT_HERSHEY_SIMPLEX, 0.55, colour, 1, cv::LINE_AA);
}
}  // namespace

class FaceRecognition : public rclcpp::Node
{
public:
  explicit FaceRecognition(const rclcpp::NodeOptions & options)
  : Node("face_recognition", options),
    people_(declare_parameter("faces_dir", "faces"))
  {
    threshold_ = declare_parameter("threshold", 0.40);
    min_face_ = declare_parameter("min_face", 30);
    const double max_fps = declare_parameter("max_fps", 5.0);
    if (!(threshold_ > 0.0 && threshold_ < 1.0)) {
      throw std::invalid_argument("threshold must be between 0 and 1");
    }
    if (min_face_ < 14 || !(max_fps > 0.0)) {
      throw std::invalid_argument("min_face must be 14 or more, and max_fps above 0");
    }
    interval_ = std::chrono::duration_cast<Clock::duration>(
      std::chrono::duration<double>(1.0 / max_fps));
    cv::setNumThreads(kThreads);

    refresh_people();
    if (people_.people().empty()) {
      RCLCPP_WARN(get_logger(), "Nobody is enrolled yet, so every face will be unknown");
    }
    // Lets people be added and removed without a restart.
    refresh_timer_ = create_wall_timer(std::chrono::seconds(2), [this]() {refresh_people();});

    faces_publisher_ = create_publisher<Detection2DArray>("~/detections", 10);
    image_publisher_ = create_publisher<Image>("~/image", 1);
    // Pictures are too large to arrive whole without the reliable mode.
    image_subscription_ = create_subscription<Image>(
      "/stereo/left/image_raw", rclcpp::QoS(1),
      [this](Image::ConstSharedPtr image) {on_image(image);});
  }

private:
  using Clock = FaceTracks::Clock;

  void refresh_people()
  {
    std::vector<std::string> problems;
    const bool changed = people_.refresh(models_, problems);
    for (const auto & problem : problems) {
      RCLCPP_WARN(get_logger(), "%s", problem.c_str());
    }
    if (changed) {
      std::string names;
      for (const auto & person : people_.people()) {
        names += (names.empty() ? "" : ", ") + person.name;
      }
      RCLCPP_INFO(get_logger(), "People I know: %s", names.empty() ? "none" : names.c_str());
    }
  }

  void on_image(const Image::ConstSharedPtr & image)
  {
    const auto now = Clock::now();
    if (now < next_) {
      return;
    }
    // Counting from the planned time keeps the average right at any camera speed.
    next_ = std::max(next_ + interval_, now);

    std::vector<Face> faces;
    std::vector<Identity> identities;
    std::vector<size_t> tracks;
    cv_bridge::CvImageConstPtr picture;
    try {
      picture = cv_bridge::toCvShare(image, sensor_msgs::image_encodings::BGR8);
      faces = models_.find(picture->image, static_cast<float>(min_face_));
      tracks = tracks_.update(faces, now);
      for (const size_t i : tracks_.to_look_at(tracks, static_cast<float>(min_face_), now)) {
        tracks_.add_look(tracks[i], models_.look(picture->image, faces[i]), now);
      }
    } catch (const std::exception & error) {
      RCLCPP_ERROR_THROTTLE(
        get_logger(), *get_clock(), 10000, "A picture could not be read: %s", error.what());
      return;
    }

    Detection2DArray result;
    result.header = image->header;
    for (size_t i = 0; i < faces.size(); ++i) {
      identities.push_back(
        tracks_.identify(tracks[i], people_.people(), static_cast<float>(threshold_)));
      vision_msgs::msg::Detection2D detection;
      detection.header = image->header;
      detection.id = std::to_string(tracks_.at(tracks[i]).id);
      detection.bbox.center.position.x = faces[i].box.x + faces[i].box.width / 2;
      detection.bbox.center.position.y = faces[i].box.y + faces[i].box.height / 2;
      detection.bbox.size_x = faces[i].box.width;
      detection.bbox.size_y = faces[i].box.height;
      detection.results.resize(1);
      detection.results[0].hypothesis.class_id =
        identities[i].name.empty() ? "unknown" : identities[i].name;
      detection.results[0].hypothesis.score = identities[i].score;
      result.detections.push_back(std::move(detection));
    }
    // Also sent when there are none, so a listener can tell "no faces" from "not running".
    faces_publisher_->publish(result);

    if (image_publisher_->get_subscription_count() > 0) {
      cv_bridge::CvImage marked(image->header, "bgr8", picture->image.clone());
      for (size_t i = 0; i < faces.size(); ++i) {
        draw(marked.image, faces[i].box, identities[i]);
      }
      image_publisher_->publish(*marked.toImageMsg());
    }
  }

  FaceModels models_;
  KnownPeople people_;
  FaceTracks tracks_;
  double threshold_ = 0.0;
  int64_t min_face_ = 0;
  Clock::duration interval_{};
  Clock::time_point next_{};
  rclcpp::TimerBase::SharedPtr refresh_timer_;
  rclcpp::Publisher<Detection2DArray>::SharedPtr faces_publisher_;
  rclcpp::Publisher<Image>::SharedPtr image_publisher_;
  rclcpp::Subscription<Image>::SharedPtr image_subscription_;
};
}  // namespace drone_camera

RCLCPP_COMPONENTS_REGISTER_NODE(drone_camera::FaceRecognition)
