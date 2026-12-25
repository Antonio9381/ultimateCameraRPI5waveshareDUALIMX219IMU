// Takes photos of one person with the drone's own camera, so face_recognition can name them.
//
//   enroll <faces folder> <name>
//
// The camera must be running. The photos stay in <faces folder>/<name>/ on this machine.

#include <sys/stat.h>
#include <unistd.h>

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <filesystem>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <cv_bridge/cv_bridge.hpp>
#include <opencv2/imgcodecs.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/image_encodings.hpp>
#include <sensor_msgs/msg/image.hpp>

#include "face_models.hpp"

namespace fs = std::filesystem;
using sensor_msgs::msg::Image;
using Clock = std::chrono::steady_clock;

namespace
{
constexpr int kPhotos = 5;
constexpr std::chrono::milliseconds kBetweenPhotos(1500);  // time to turn the head
constexpr std::chrono::seconds kGiveUpAfter(60);
constexpr float kSmallestFace = 60;  // pixels wide. Closer than recognising needs, for detail
constexpr float kSamePerson = 0.3f;
const char * const kPoses[kPhotos] = {
  "Look at the camera", "Turn your head a little to the left", "Now a little to the right",
  "Chin up a little", "Chin down a little"};

// Why a name can't be used as a folder, or nothing when it can.
std::optional<std::string> name_problem(const std::string & name)
{
  if (name.empty() || name.size() > 60) {
    return "The name must have 1 to 60 letters";
  }
  if (name[0] == '.' || name[0] == '-' || name.find('/') != std::string::npos) {
    return "The name can't start with '.' or '-', or contain '/'";
  }
  for (const unsigned char c : name) {
    if (c < ' ' || c == 127) {
      return "The name has a character that can't be used";
    }
  }
  if (name == "unknown") {
    return "'unknown' is the name for strangers. Pick another";
  }
  return std::nullopt;
}

// In Docker this runs as root, so hand the files to whoever owns the repo. Only they can read them.
void make_private(const fs::path & path, const fs::path & like, mode_t mode)
{
  struct stat owner;
  if (stat(like.c_str(), &owner) != 0 || chown(path.c_str(), owner.st_uid, owner.st_gid) != 0) {
    std::fprintf(stderr, "Could not change the owner of %s\n", path.c_str());
  }
  chmod(path.c_str(), mode);
}

// The face with some room around it, so the rest of the picture isn't stored.
cv::Mat crop(const cv::Mat & picture, const cv::Rect2f & box)
{
  const float room = 0.6f * std::max(box.width, box.height);
  const cv::Rect2f area(
    box.x - room, box.y - room, box.width + 2 * room, box.height + 2 * room);
  return picture(cv::Rect(area) & cv::Rect({0, 0}, picture.size()));
}
}  // namespace

int main(int argc, char ** argv)
{
  const auto arguments = rclcpp::init_and_remove_ros_arguments(argc, argv);
  if (arguments.size() != 3) {
    std::fprintf(stderr, "Give one name, in quotes if it has spaces\n");
    return 2;
  }
  const std::string & name = arguments[2];
  if (const auto problem = name_problem(name)) {
    std::fprintf(stderr, "%s\n", problem->c_str());
    return 2;
  }
  const fs::path faces = fs::absolute(arguments[1]), folder = faces / name;

  FaceModels models;
  const auto node = std::make_shared<rclcpp::Node>("enroll");
  Image::ConstSharedPtr newest;
  const auto subscription = node->create_subscription<Image>(
    "/stereo/left/image_raw", rclcpp::QoS(1),
    [&](Image::ConstSharedPtr image) {newest = std::move(image);});

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);

  std::vector<cv::Mat> photos;
  Look sum = Look::zeros();
  std::string told;
  const auto tell = [&](const std::string & text) {  // once, not for every picture
      if (text != told) {
        std::printf("%s\n", text.c_str());
        std::fflush(stdout);
        told = text;
      }
    };
  bool any_picture = false;
  const auto start = Clock::now();
  auto next = start + kBetweenPhotos;
  tell(std::string(kPoses[0]) + ", about an arm's length away");
  while (rclcpp::ok() && photos.size() < kPhotos) {
    if (Clock::now() - start > kGiveUpAfter) {
      std::fprintf(
        stderr, any_picture ? "Not enough good photos after a minute. Nothing was saved\n" :
        "No pictures from the camera. Start it first with ./docker.sh run\n");
      rclcpp::shutdown();
      return 1;
    }
    executor.spin_once(std::chrono::milliseconds(50));
    if (!newest) {
      continue;
    }
    any_picture = true;
    const auto image = std::exchange(newest, nullptr);
    if (Clock::now() < next) {
      continue;
    }
    cv_bridge::CvImageConstPtr picture;
    try {
      picture = cv_bridge::toCvShare(image, sensor_msgs::image_encodings::BGR8);
    } catch (const cv_bridge::Exception & error) {
      std::fprintf(stderr, "The camera's pictures can't be read: %s\n", error.what());
      rclcpp::shutdown();
      return 1;
    }
    std::string problem;
    const auto face = only_face(models.find(picture->image, kSmallestFace / 2), problem);
    if (face.empty()) {
      tell("Waiting: " + problem);
      continue;
    }
    if (face[0].box.width < kSmallestFace) {
      tell("Waiting: come closer");
      continue;
    }
    const Look look = models.look(picture->image, face[0]);
    if (!photos.empty() && normalized(sum).dot(look) < kSamePerson) {
      tell("Waiting: this doesn't look like the person in the first photo");
      continue;
    }
    sum += look;
    photos.push_back(crop(picture->image, face[0].box).clone());
    tell("Photo " + std::to_string(photos.size()) + " of " + std::to_string(kPhotos) + " taken");
    if (photos.size() < kPhotos) {
      tell(kPoses[photos.size()]);
    }
    next = Clock::now() + kBetweenPhotos;
  }
  const bool finished = photos.size() == kPhotos;
  rclcpp::shutdown();
  if (!finished) {
    std::fprintf(stderr, "Stopped. Nothing was saved\n");
    return 1;
  }

  try {
    const fs::path repo = faces.parent_path();
    for (const auto & path : {faces, folder}) {
      if (fs::create_directory(path)) {
        make_private(path, repo, 0700);
      }
    }
    // Named by time, so enrolling the same person again adds photos.
    const auto stamp = std::to_string(std::chrono::duration_cast<std::chrono::seconds>(
        std::chrono::system_clock::now().time_since_epoch()).count());
    for (size_t i = 0; i < photos.size(); ++i) {
      const fs::path path = folder / (stamp + "-" + std::to_string(i + 1) + ".png");
      if (!cv::imwrite(path.string(), photos[i])) {
        throw std::runtime_error("Could not write " + path.string());
      }
      make_private(path, repo, 0600);
    }
  } catch (const std::exception & error) {
    std::fprintf(stderr, "The photos could not be saved: %s\n", error.what());
    return 1;
  }
  std::printf("Saved %d photos of %s in faces/%s\n", kPhotos, name.c_str(), name.c_str());
  return 0;
}
