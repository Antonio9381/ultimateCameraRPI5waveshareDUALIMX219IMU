#pragma once

#include <algorithm>
#include <string>

#include <opencv2/imgproc.hpp>

namespace drone_camera
{
// Draws a box with a label that stays inside the picture.
inline void draw_box(
  cv::Mat & picture, const cv::Rect & box, const std::string & label, const cv::Scalar & color,
  int thickness)
{
  const cv::Scalar black(0, 0, 0);
  const auto font = cv::FONT_HERSHEY_SIMPLEX;
  cv::rectangle(picture, box, color, thickness, cv::LINE_AA);
  const int width = cv::getTextSize(label, font, 0.55, 4, nullptr).width;
  const cv::Point at(
    std::max(std::min(box.x, picture.cols - width - 2), 2), box.y > 24 ? box.y - 8 : box.y + 20);
  cv::putText(picture, label, at, font, 0.55, black, 4, cv::LINE_AA);
  cv::putText(picture, label, at, font, 0.55, color, 1, cv::LINE_AA);
}
}  // namespace drone_camera
