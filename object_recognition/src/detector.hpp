#pragma once

#include <memory>
#include <string>
#include <vector>

#include <onnxruntime_cxx_api.h>
#include <opencv2/core.hpp>

namespace drone_camera
{
struct Detection
{
  cv::Rect2f box;  // in pixels of the picture that was given
  int label = 0;   // position in kLabels
  float score = 0;
};

// Runs EfficientDet-Lite0 on the processor.
class Detector
{
public:
  Detector(const std::string & model_path, int threads);

  // The picture must be 8-bit RGB. The best detection comes first.
  std::vector<Detection> detect(const cv::Mat & rgb, float min_score);

private:
  Ort::Env env_;
  std::unique_ptr<Ort::Session> session_;
  std::vector<cv::Vec4f> anchors_;  // centre x, centre y, width, height
  cv::Mat input_;
};
}  // namespace drone_camera
