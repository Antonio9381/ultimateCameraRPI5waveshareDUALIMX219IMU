#pragma once

#include <array>
#include <memory>
#include <string>
#include <vector>

#include <opencv2/core.hpp>

namespace drone_camera
{
struct Hand
{
  std::array<cv::Point2f, 21> points;  // joints in the picture, in pixels. 0 is the wrist
  std::string gesture;  // one of the names in recognizer.cpp, or "none"
  float score = 0;  // how sure the model is of the gesture, 0 to 1
};

// Finds hands in a series of pictures and names the gesture each one makes.
//
// Looking for a hand is the slow part. A hand that was found is followed from picture to picture
// instead, so the search only runs while fewer than `max_hands` are in view.
class Recognizer
{
public:
  Recognizer(const std::string & model_folder, int max_hands);
  ~Recognizer();

  // Takes a BGR picture. The largest hand comes first.
  std::vector<Hand> recognize(const cv::Mat & picture);

private:
  struct Models;
  std::unique_ptr<Models> models_;
  size_t max_hands_;
  std::vector<cv::RotatedRect> followed_;  // where each hand should be in the next picture
  size_t search_step_ = 0;
};
}  // namespace drone_camera
