#include "reader.hpp"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <utility>

#include <ZXing/ReadBarcode.h>

#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>

namespace
{
// Pictures up to this wide are doubled before reading. It lets small, distant codes be read.
constexpr int kDoubleUpTo = 960;

float sample(const cv::Mat & gray, cv::Point2f at)
{
  const float x = std::clamp(at.x, 0.0f, gray.cols - 1.001f);
  const float y = std::clamp(at.y, 0.0f, gray.rows - 1.001f);
  const int left = static_cast<int>(x), top = static_cast<int>(y);
  const float dx = x - left, dy = y - top;
  const uchar * upper = gray.ptr<uchar>(top) + left;
  const uchar * lower = gray.ptr<uchar>(top + 1) + left;
  return (upper[0] * (1 - dx) + upper[1] * dx) * (1 - dy) +
         (lower[0] * (1 - dx) + lower[1] * dx) * dy;
}

// ZXing gives corners in whole pixels, which is too rough to measure distance with. This finds
// the edge of the black squares along each side, fits a line to it, and crosses the lines.
// `modules` is how many small squares wide the code is.
Corners refine(const cv::Mat & gray, const Corners & rough, int modules)
{
  const cv::Point2f center = (rough[0] + rough[1] + rough[2] + rough[3]) / 4;
  std::array<cv::Vec4f, 4> lines;
  for (int side = 0; side < 4; ++side) {
    const cv::Point2f from = rough[side], along = rough[(side + 1) % 4] - from;
    const float length = static_cast<float>(cv::norm(along));
    if (length < modules) {
      return rough;
    }
    cv::Point2f outward(along.y / length, -along.x / length);
    if (outward.dot(from + along / 2 - center) < 0) {
      outward = -outward;
    }
    // Far enough to cover the rough corners' error, without reaching the next row of squares.
    const float module = length / modules;
    const float reach = std::max(1.5f, 0.75f * module);
    std::vector<cv::Point2f> edge;
    for (int i = 0; i < modules; ++i) {
      const cv::Point2f base = from + along * ((i + 0.5f) / modules);
      // Only a black square next to the white margin has an edge here.
      const float white = sample(gray, base + outward * (1.5f * module));
      const float black = sample(gray, base - outward * (0.5f * module));
      if (white - black < 25) {
        continue;
      }
      // The edge is where the brightness passes halfway, going outwards.
      const float middle = (white + black) / 2;
      constexpr float step = 0.25f;
      float before = sample(gray, base - outward * reach);
      for (float at = -reach + step; at <= reach; at += step) {
        const float here = sample(gray, base + outward * at);
        if (before < middle && here >= middle) {
          edge.push_back(base + outward * (at - step * (here - middle) / (here - before)));
          break;
        }
        before = here;
      }
    }
    if (edge.size() < 5) {
      return rough;
    }
    cv::fitLine(edge, lines[side], cv::DIST_HUBER, 0, 0.01, 0.01);
  }

  Corners corners;
  for (int i = 0; i < 4; ++i) {
    // Corner i is where side i meets the side before it.
    const cv::Vec4f & a = lines[(i + 3) % 4], & b = lines[i];
    const float cross = a[0] * b[1] - a[1] * b[0];
    if (std::abs(cross) < 0.05f) {
      return rough;
    }
    const float along = ((b[2] - a[2]) * b[1] - (b[3] - a[3]) * b[0]) / cross;
    corners[i] = {a[2] + along * a[0], a[3] + along * a[1]};
    if (cv::norm(corners[i] - rough[i]) > 4 + 2 * cv::norm(rough[0] - rough[2]) / modules) {
      return rough;  // a bad fit
    }
  }
  return corners;
}
ZXing::Results scan(const cv::Mat & picture)
{
  // Codes that were found but not understood are kept too, for a second try.
  const auto options = ZXing::ReaderOptions().setFormats(ZXing::BarcodeFormat::QRCode)
    .setTryInvert(false).setTryDownscale(false).setReturnErrors(true);
  return ZXing::ReadBarcodes(
    {picture.data, picture.cols, picture.rows, ZXing::ImageFormat::Lum,
      static_cast<int>(picture.step)}, options);
}

// The smallest codes have no mark near their fourth corner, so ZXing guesses where it is and
// often fails when the code is tilted. With the real corners the code can be drawn square-on.
std::optional<std::string> read_straightened(
  const cv::Mat & gray, const Corners & corners, int modules)
{
  constexpr float cell = 8, margin = 4 * cell;
  const float low = margin - 0.5f, high = margin + modules * cell - 0.5f;
  const Corners square = {{{low, low}, {high, low}, {high, high}, {low, high}}};
  const int width = static_cast<int>(modules * cell + 2 * margin);
  cv::Mat straight;
  cv::warpPerspective(
    gray, straight, cv::getPerspectiveTransform(corners.data(), square.data()), {width, width},
    cv::INTER_LINEAR, cv::BORDER_REPLICATE);
  for (const auto & found : scan(straight)) {
    if (found.isValid() && !found.isMirrored()) {
      return found.text();
    }
  }
  return std::nullopt;
}
}  // namespace

std::vector<Code> read_codes(const cv::Mat & gray)
{
  if (gray.cols < 2 || gray.rows < 2) {
    return {};
  }
  const int scale = gray.cols <= kDoubleUpTo ? 2 : 1;
  cv::Mat picture = gray;
  if (scale > 1) {
    cv::resize(gray, picture, {}, scale, scale, cv::INTER_CUBIC);
  }
  std::vector<Code> codes;
  for (const auto & found : scan(picture)) {
    if (found.isMirrored()) {
      continue;  // a reflection isn't where it seems to be
    }
    // A failed read doesn't give the version, but version 1 is the one that needs the second try.
    const int version = found.isValid() ? std::atoi(found.version().c_str()) : 1;
    const int modules = 17 + 4 * version;
    Corners rough;
    for (int i = 0; i < 4; ++i) {
      const auto & corner = found.position()[i];
      rough[i] = (cv::Point2f(corner.x, corner.y) + cv::Point2f(0.5f, 0.5f)) / scale -
        cv::Point2f(0.5f, 0.5f);
    }
    Corners corners = rough;
    for (int pass = 0; pass < 3; ++pass) {
      corners = refine(gray, corners, modules);  // each pass starts closer to the real edges
    }
    if (found.isValid()) {
      codes.push_back({found.text(), corners});
    } else if (auto text = read_straightened(gray, corners, modules)) {
      codes.push_back({std::move(*text), corners});
    }
  }
  return codes;
}

std::optional<Pose> locate(
  const Corners & corners, double size, const cv::Matx33d & camera_matrix,
  const std::vector<double> & distortion)
{
  const double half = size / 2;
  const std::vector<cv::Point3d> square = {
    {-half, half, 0}, {half, half, 0}, {half, -half, 0}, {-half, -half, 0}};
  const std::vector<cv::Point2f> points(corners.begin(), corners.end());
  cv::Vec3d turn, position;
  if (!cv::solvePnP(
      square, points, camera_matrix, distortion, turn, position, false,
      cv::SOLVEPNP_IPPE_SQUARE) || !(position[2] > 0) || !std::isfinite(cv::norm(position)))
  {
    return std::nullopt;
  }
  Pose pose{position, {}};
  cv::Rodrigues(turn, pose.rotation);
  return pose;
}
