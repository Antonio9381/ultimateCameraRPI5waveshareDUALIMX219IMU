#include "detector.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <stdexcept>

#include <opencv2/imgproc.hpp>

#include "labels.hpp"

namespace drone_camera
{
namespace
{
constexpr int kInputSize = 320;
constexpr size_t kMostDetections = 50;
constexpr const char * kInputName = "serving_default_images:0";
constexpr const char * kScoresName = "StatefulPartitionedCall:1";
constexpr const char * kBoxesName = "StatefulPartitionedCall:0";

// The boxes the model's answers are measured from. They must match how it was trained.
std::vector<cv::Vec4f> make_anchors()
{
  std::vector<cv::Vec4f> anchors;
  for (const int cells : {40, 20, 10, 5, 3}) {
    const float stride = static_cast<float>(kInputSize) / cells;
    for (int row = 0; row < cells; ++row) {
      for (int column = 0; column < cells; ++column) {
        for (const float octave : {0.0f, 1.0f / 3, 2.0f / 3}) {
          const float size = 3.0f * stride * std::exp2(octave);
          for (const float aspect : {1.0f, 2.0f, 0.5f}) {
            const float root = std::sqrt(aspect);
            anchors.emplace_back(
              (column + 0.5f) * stride, (row + 0.5f) * stride, size * root, size / root);
          }
        }
      }
    }
  }
  return anchors;
}

float overlap(const cv::Rect2f & a, const cv::Rect2f & b)
{
  const float shared = (a & b).area();
  return shared / (a.area() + b.area() - shared);
}
}  // namespace

Detector::Detector(const std::string & model_path, int threads)
: env_(ORT_LOGGING_LEVEL_WARNING, "drone_camera"), anchors_(make_anchors())
{
  env_.DisableTelemetryEvents();
  Ort::SessionOptions options;
  options.SetIntraOpNumThreads(threads);
  // Waiting threads would otherwise keep the processor busy between pictures.
  options.AddConfigEntry("session.intra_op.allow_spinning", "0");
  session_ = std::make_unique<Ort::Session>(env_, model_path.c_str(), options);
}

std::vector<Detection> Detector::detect(const cv::Mat & rgb, float min_score)
{
  if (rgb.empty() || rgb.type() != CV_8UC3) {
    throw std::invalid_argument("the picture must be 8-bit RGB");
  }
  // The model was trained on pictures that keep their shape, with grey filling the rest.
  const float scale = static_cast<float>(kInputSize) / std::max(rgb.cols, rgb.rows);
  const cv::Size size(
    std::max(1, static_cast<int>(std::lround(rgb.cols * scale))),
    std::max(1, static_cast<int>(std::lround(rgb.rows * scale))));
  input_.create(kInputSize, kInputSize, CV_8UC3);
  input_.setTo(cv::Scalar::all(127));
  cv::resize(rgb, input_(cv::Rect({0, 0}, size)), size, 0, 0, cv::INTER_AREA);

  const std::array<int64_t, 4> shape{1, kInputSize, kInputSize, 3};
  const auto memory = Ort::MemoryInfo::CreateCpu(OrtArenaAllocator, OrtMemTypeDefault);
  const auto input = Ort::Value::CreateTensor<uint8_t>(
    memory, input_.data, input_.total() * 3, shape.data(), shape.size());
  const std::array<const char *, 2> outputs{kScoresName, kBoxesName};
  const auto answers = session_->Run(
    Ort::RunOptions{nullptr}, &kInputName, &input, 1, outputs.data(), outputs.size());
  if (answers[0].GetTensorTypeAndShapeInfo().GetElementCount() != anchors_.size() * kLabels.size() ||
    answers[1].GetTensorTypeAndShapeInfo().GetElementCount() != anchors_.size() * 4)
  {
    throw std::runtime_error("the model file does not match this program");
  }
  const float * scores = answers[0].GetTensorData<float>();
  const float * offsets = answers[1].GetTensorData<float>();

  const cv::Rect2f picture(0, 0, rgb.cols, rgb.rows);
  std::vector<Detection> candidates;
  for (size_t i = 0; i < anchors_.size(); ++i) {
    const float * row = scores + i * kLabels.size();
    const auto best = std::max_element(row, row + kLabels.size()) - row;
    if (row[best] < min_score || !*kLabels[best]) {
      continue;
    }
    const auto & anchor = anchors_[i];
    const float * offset = offsets + i * 4;  // y, x, height, width
    const float width = std::exp(offset[3]) * anchor[2];
    const float height = std::exp(offset[2]) * anchor[3];
    const float x = offset[1] * anchor[2] + anchor[0] - width / 2;
    const float y = offset[0] * anchor[3] + anchor[1] - height / 2;
    const cv::Rect2f box =
      cv::Rect2f(x / scale, y / scale, width / scale, height / scale) & picture;
    if (box.width >= 1 && box.height >= 1) {
      candidates.push_back({box, static_cast<int>(best), row[best]});
    }
  }
  std::stable_sort(
    candidates.begin(), candidates.end(),
    [](const auto & a, const auto & b) {return a.score > b.score;});

  // Many anchors find the same object, so keep the best one. Two names for one object, such as
  // car and truck, overlap almost completely.
  std::vector<Detection> kept;
  for (const auto & candidate : candidates) {
    const bool repeated = std::any_of(
      kept.begin(), kept.end(), [&](const Detection & other) {
        return overlap(candidate.box, other.box) > (candidate.label == other.label ? 0.5f : 0.8f);
      });
    if (!repeated) {
      kept.push_back(candidate);
      if (kept.size() == kMostDetections) {
        break;
      }
    }
  }
  return kept;
}
}  // namespace drone_camera
