#pragma once

#include <array>
#include <optional>
#include <vector>

#include <opencv2/core.hpp>

struct GateSettings
{
  double width = 1.5;   // metres, between the outer edges of the pink parts
  double height = 1.5;
  // Pink, as hue in degrees (0 to 360) and saturation and brightness (0 to 255).
  // If hue_min is above hue_max, the range passes through red (360 = 0).
  int hue_min = 290;
  int hue_max = 345;
  int saturation_min = 80;
  int brightness_min = 70;
  int min_area = 12;    // pixels. Smaller pink spots are ignored
};

struct CameraModel
{
  cv::Matx33d matrix;
  std::vector<double> distortion;  // empty when the lens has none
};

struct Gate
{
  // Camera axes: x right, y down, z forward. Metres.
  cv::Vec3d centre;
  cv::Matx33d rotation;  // the gate's own axes, which match the camera's when it is seen head-on
  double distance;       // from the camera to the gate's centre, in a straight line
  std::array<cv::Point2f, 4> corners;  // in the picture: top left, top right, bottom right, bottom left
};

// Finds gates marked with a pink patch in each corner, or with a whole pink frame.
class GateDetector
{
public:
  // image has 3 channels of 8 bits. Returns the nearest gate, or nothing.
  std::optional<Gate> find(
    const cv::Mat & image, bool is_rgb, const CameraModel & camera, const GateSettings & settings);

  // The pink pixels of the last picture.
  const cv::Mat & mask() const {return mask_;}

private:
  struct Patch
  {
    std::vector<cv::Point2f> outline;  // convex, with the lens distortion removed
    cv::Point2f centre;
    double area;    // pixels
    bool has_opening;  // a frame that goes all the way round
  };

  using PatchGroup = std::array<const Patch *, 4>;

  static double real_size_ratio(
    const PatchGroup & group, const Gate & gate, const CameraModel & camera);
  void find_patches(
    const cv::Mat & image, bool is_rgb, const CameraModel & camera, const GateSettings & settings);

  // Kept between pictures so their memory is reused.
  cv::Mat hsv_, mask_, mask_part_;
  std::vector<Patch> patches_;
};
