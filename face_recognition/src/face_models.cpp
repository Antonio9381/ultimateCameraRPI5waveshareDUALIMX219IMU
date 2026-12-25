#include "face_models.hpp"

#include <algorithm>
#include <cmath>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <opencv2/imgproc.hpp>

namespace
{
// The detector starts to miss faces that are narrower than this.
constexpr float kDetectorNeeds = 14;
// The detector fails on pictures with a side much shorter than this.
constexpr int kDetectorSide = 128;
constexpr float kDetectorScore = 0.8f;
}  // namespace

Look normalized(const Look & look)
{
  const double length = cv::norm(look);
  return length > 0 ? look * static_cast<float>(1 / length) : look;
}

FaceModels::FaceModels()
{
  const std::string folder =
    ament_index_cpp::get_package_share_directory("drone_camera_face_recognition") + "/models/";
  detector_ = cv::FaceDetectorYN::create(
    folder + "face_detection_yunet_2022mar.onnx", "", {320, 320}, kDetectorScore);
  recognizer_ = cv::FaceRecognizerSF::create(
    folder + "face_recognition_sface_2021dec.onnx", "");
}

std::vector<Face> FaceModels::find(const cv::Mat & bgr, float smallest)
{
  const int side = std::min(bgr.cols, bgr.rows);
  if (side < kDetectorSide) {
    return {};
  }
  const double scale = std::min(
    1.0, std::max<double>(kDetectorNeeds / smallest, static_cast<double>(kDetectorSide) / side));
  cv::Mat picture = bgr;
  if (scale < 1) {
    cv::resize(bgr, picture, {}, scale, scale, cv::INTER_AREA);
  }
  detector_->setInputSize(picture.size());
  cv::Mat found;
  detector_->detect(picture, found);

  std::vector<Face> faces;
  for (int i = 0; i < found.rows; ++i) {
    // A row is the box (x, y, width, height), five points on the face (x, y) and a score.
    cv::Mat row = found.row(i).clone();
    row.colRange(0, 14) /= scale;
    const float * at = row.ptr<float>();
    const cv::Rect2f box(at[0], at[1], at[2], at[3]);
    // Also skips results that aren't numbers.
    if (box.width >= 1 && box.height >= 1 && std::isfinite(box.x) && std::isfinite(box.y)) {
      faces.push_back({box, row});
    }
  }
  std::sort(faces.begin(), faces.end(), [](const Face & a, const Face & b) {
      return a.box.area() > b.box.area();
    });
  return faces;
}

Look FaceModels::look(const cv::Mat & bgr, const Face & face)
{
  cv::Mat straight, feature;
  recognizer_->alignCrop(bgr, face.row, straight);
  recognizer_->feature(straight, feature);
  return normalized(Look(feature.ptr<float>()));
}

std::vector<Face> only_face(const std::vector<Face> & faces, std::string & problem)
{
  if (faces.empty()) {
    problem = "no face was found";
    return {};
  }
  if (faces.size() > 1 && faces[1].box.area() > 0.3f * faces[0].box.area()) {
    problem = "there is more than one face";
    return {};
  }
  return {faces[0]};
}
