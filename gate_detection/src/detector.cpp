// Finds a gate's four outer corners by colour, then works out where the gate must be for its
// known size to look like that. Uses one picture and no depth map, to keep the delay short.

#include "detector.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>

namespace
{
constexpr size_t kMaxPatches = 12;       // 12 patches make 495 groups of four to try
constexpr double kMaxAreaRatio = 6.0;    // between the largest and smallest corner patch
constexpr double kMaxRealAreaRatio = 2.5;  // the same, after allowing for each patch's distance
constexpr double kMinOpening = 0.25;     // part of a frame's outline that must be open
constexpr double kMaxMismatch = 0.04;    // corner error, as a part of the gate's size in the picture
constexpr double kMinMismatch = 1.5;     // pixels. Small gates are never exact

using Quad = std::array<cv::Point2f, 4>;

double cross(const cv::Point2f & a, const cv::Point2f & b)
{
  return static_cast<double>(a.x) * b.y - static_cast<double>(a.y) * b.x;
}

// Shrinks a convex outline to four sides. Each step drops the side whose two neighbours can be
// extended to meet with the least added area. This leaves the long straight sides, so square,
// L-shaped and round patches all work.
std::optional<Quad> fit_quad(std::vector<cv::Point2f> points)
{
  while (points.size() > 4) {
    const size_t n = points.size();
    double least = std::numeric_limits<double>::max();
    size_t drop = n;
    cv::Point2f meeting;
    for (size_t i = 0; i < n; ++i) {
      const auto & before = points[(i + n - 1) % n];
      const auto & a = points[i];
      const auto & b = points[(i + 1) % n];
      const auto & after = points[(i + 2) % n];
      const cv::Point2f d1 = a - before, d2 = after - b;
      const double turn = cross(d1, d2);
      if (std::abs(turn) < 1e-9) {
        continue;
      }
      const double t = cross(b - a, d2) / turn;
      if (t < 0 || cross(d1, b - a) * turn < 0) {
        continue;  // the neighbours move apart, so they never meet
      }
      const cv::Point2f point = a + d1 * static_cast<float>(t);
      const double added = std::abs(cross(b - a, point - a));
      if (added < least) {
        least = added;
        drop = i;
        meeting = point;
      }
    }
    if (drop == n) {
      return std::nullopt;
    }
    points[drop] = meeting;
    points.erase(points.begin() + static_cast<long>((drop + 1) % n));
  }
  if (points.size() < 4) {
    return std::nullopt;
  }

  // Put the corners in clockwise order, starting at the top left. This assumes that the drone
  // rolls less than 45 degrees. Beyond that a square gate still gets the right position.
  Quad quad;
  std::copy(points.begin(), points.end(), quad.begin());
  if (cross(quad[1] - quad[0], quad[2] - quad[1]) < 0) {
    std::reverse(quad.begin(), quad.end());
  }
  const auto first = std::min_element(quad.begin(), quad.end(), [](const auto & a, const auto & b) {
        return a.x + a.y < b.x + b.y;
      });
  std::rotate(quad.begin(), first, quad.end());
  return quad;
}

struct Fit
{
  Gate gate;
  double mismatch;  // 0 is perfect, 1 is the most that is accepted
};

std::optional<Fit> fit_gate(
  const std::vector<cv::Point2f> & outline, const CameraModel & camera, const GateSettings & settings)
{
  const auto fitted = fit_quad(outline);
  if (!fitted) {
    return std::nullopt;
  }
  const Quad & quad = *fitted;
  const double size = std::sqrt(cv::contourArea(quad));
  if (size < 4.0 || !cv::isContourConvex(quad)) {
    return std::nullopt;
  }

  const float x = static_cast<float>(settings.width / 2);
  const float y = static_cast<float>(settings.height / 2);
  const std::array<cv::Point3f, 4> model{{{-x, -y, 0}, {x, -y, 0}, {x, y, 0}, {-x, y, 0}}};
  std::vector<cv::Mat> rotations, positions;
  std::vector<double> errors;
  cv::solvePnPGeneric(
    model, quad, camera.matrix, cv::noArray(), rotations, positions, false,
    cv::SOLVEPNP_IPPE, cv::noArray(), cv::noArray(), errors);
  if (errors.empty() || !std::isfinite(errors[0])) {
    return std::nullopt;
  }

  // The best answer comes first.
  Fit fit;
  fit.mismatch = errors[0] / std::max(kMinMismatch, kMaxMismatch * size);
  fit.gate.centre = cv::Vec3d(positions[0].ptr<double>());
  cv::Rodrigues(rotations[0], fit.gate.rotation);
  fit.gate.distance = cv::norm(fit.gate.centre);
  fit.gate.corners = quad;
  if (fit.mismatch > 1.0 || fit.gate.centre[2] <= 0) {
    return std::nullopt;
  }
  return fit;
}
}  // namespace

// How much the patches differ in real size. 1 means that all four are the same, as on one gate.
double GateDetector::real_size_ratio(
  const PatchGroup & group, const Gate & gate, const CameraModel & camera)
{
  // Where the line of sight through a patch meets the gate's plane tells how far away it is.
  const cv::Vec3d normal(gate.rotation(0, 2), gate.rotation(1, 2), gate.rotation(2, 2));
  const double plane = normal.dot(gate.centre);
  double least = std::numeric_limits<double>::max(), most = 0;
  for (const auto * patch : group) {
    const cv::Vec3d ray(
      (patch->centre.x - camera.matrix(0, 2)) / camera.matrix(0, 0),
      (patch->centre.y - camera.matrix(1, 2)) / camera.matrix(1, 1), 1.0);
    const double depth = plane / normal.dot(ray);
    if (!std::isfinite(depth) || depth <= 0) {
      return std::numeric_limits<double>::max();
    }
    // A patch looks smaller with the square of its distance, and again when seen at an angle.
    const double real = patch->area * depth * depth * depth;
    least = std::min(least, real);
    most = std::max(most, real);
  }
  return most / least;
}

void GateDetector::find_patches(
  const cv::Mat & image, bool is_rgb, const CameraModel & camera, const GateSettings & settings)
{
  cv::cvtColor(image, hsv_, is_rgb ? cv::COLOR_RGB2HSV : cv::COLOR_BGR2HSV);
  // OpenCV stores hue as 0 to 179.
  const int low = settings.hue_min / 2, high = settings.hue_max / 2;
  const auto select = [&](int from, int to, cv::Mat & result) {
      cv::inRange(
        hsv_, cv::Scalar(from, settings.saturation_min, settings.brightness_min),
        cv::Scalar(to, 255, 255), result);
    };
  if (low <= high) {
    select(low, high, mask_);
  } else {
    select(low, 180, mask_);
    select(0, high, mask_part_);
    mask_ |= mask_part_;
  }

  std::vector<std::vector<cv::Point>> contours;
  std::vector<cv::Vec4i> links;
  cv::findContours(mask_, contours, links, cv::RETR_CCOMP, cv::CHAIN_APPROX_SIMPLE);

  patches_.clear();
  std::vector<cv::Point2f> points;
  for (size_t i = 0; i < contours.size(); ++i) {
    if (links[i][3] >= 0) {
      continue;  // a hole inside a patch
    }
    // Counts the edge pixels too, which contourArea leaves out.
    const auto pixels = [](const std::vector<cv::Point> & c) {
        return cv::contourArea(c) + cv::arcLength(c, true) / 2 + 1;
      };
    const double area = pixels(contours[i]);
    if (area < settings.min_area) {
      continue;
    }
    double opening = 0;
    for (int hole = links[i][2]; hole >= 0; hole = links[hole][0]) {
      opening += cv::contourArea(contours[hole]);
    }

    Patch patch;
    patch.area = area;
    patch.has_opening = opening > kMinOpening * area;
    points.assign(contours[i].begin(), contours[i].end());
    if (!camera.distortion.empty()) {
      cv::undistortPoints(
        points, points, camera.matrix, camera.distortion, cv::noArray(), camera.matrix);
    }
    cv::convexHull(points, patch.outline);
    const auto box = cv::boundingRect(patch.outline);
    patch.centre = cv::Point2f(box.x + box.width / 2.0f, box.y + box.height / 2.0f);
    patches_.push_back(std::move(patch));
  }
  if (patches_.size() > kMaxPatches) {
    std::nth_element(
      patches_.begin(), patches_.begin() + kMaxPatches, patches_.end(),
      [](const Patch & a, const Patch & b) {return a.area > b.area;});
    patches_.resize(kMaxPatches);
  }
}

std::optional<Gate> GateDetector::find(
  const cv::Mat & image, bool is_rgb, const CameraModel & camera, const GateSettings & settings)
{
  find_patches(image, is_rgb, camera, settings);

  struct Candidate
  {
    Gate gate;
    double cost;       // lower is a better match
    unsigned patches;  // one bit for each patch it uses
  };
  std::vector<Candidate> candidates;

  for (size_t i = 0; i < patches_.size(); ++i) {
    if (patches_[i].has_opening) {
      if (const auto fit = fit_gate(patches_[i].outline, camera, settings)) {
        candidates.push_back({fit->gate, fit->mismatch * fit->mismatch, 1u << i});
      }
    }
  }

  const size_t n = patches_.size();
  std::vector<cv::Point2f> points, outline;
  for (size_t a = 0; a < n; ++a) {
    for (size_t b = a + 1; b < n; ++b) {
      for (size_t c = b + 1; c < n; ++c) {
        for (size_t d = c + 1; d < n; ++d) {
          const PatchGroup group{&patches_[a], &patches_[b], &patches_[c], &patches_[d]};
          const auto [small, large] = std::minmax_element(
            group.begin(), group.end(),
            [](const Patch * p, const Patch * q) {return p->area < q->area;});
          if ((*large)->area > kMaxAreaRatio * (*small)->area) {
            continue;
          }
          // Each patch must be a corner of the shape, so none may lie between the others.
          points.clear();
          for (const auto * patch : group) {
            points.push_back(patch->centre);
          }
          cv::convexHull(points, outline);
          if (outline.size() < 4) {
            continue;
          }
          points.clear();
          for (const auto * patch : group) {
            points.insert(points.end(), patch->outline.begin(), patch->outline.end());
          }
          cv::convexHull(points, outline);
          const auto fit = fit_gate(outline, camera, settings);
          if (!fit) {
            continue;
          }
          const double uneven =
            std::log(real_size_ratio(group, fit->gate, camera)) / std::log(kMaxRealAreaRatio);
          if (uneven < 1.0) {
            candidates.push_back(
              {fit->gate, fit->mismatch * fit->mismatch + uneven * uneven,
                1u << a | 1u << b | 1u << c | 1u << d});
          }
        }
      }
    }
  }

  // Four patches of two different gates can look like a gate too, but the real ones match better.
  // So take the best matches first, use each patch once, and then pick the nearest gate.
  std::sort(candidates.begin(), candidates.end(), [](const Candidate & p, const Candidate & q) {
      return p.cost < q.cost;
    });
  std::optional<Gate> nearest;
  unsigned used = 0;
  for (const auto & candidate : candidates) {
    if (used & candidate.patches) {
      continue;
    }
    used |= candidate.patches;
    if (!nearest || candidate.gate.distance < nearest->distance) {
      nearest = candidate.gate;
    }
  }
  return nearest;
}
