#pragma once

#include <array>
#include <optional>
#include <string>
#include <vector>

#include <opencv2/core.hpp>

// Corners of the code's black area in the picture, in pixels. They follow the code, not the
// picture: top left, top right, bottom right, bottom left, as when the code is held upright.
using Corners = std::array<cv::Point2f, 4>;

struct Code
{
  std::string text;  // UTF-8
  Corners corners;
};

// Finds every QR code in a grey picture.
std::vector<Code> read_codes(const cv::Mat & gray);

struct Pose
{
  cv::Vec3d position;  // the code's centre: metres right of, below and in front of the camera
  cv::Matx33d rotation;  // the code's axes: x to its right, y to its top, z out of its face
};

// Works out where a code of a known width (metres) is. Empty when the corners don't fit one.
std::optional<Pose> locate(
  const Corners & corners, double size, const cv::Matx33d & camera_matrix,
  const std::vector<double> & distortion);
