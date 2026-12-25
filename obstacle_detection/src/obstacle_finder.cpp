#include "obstacle_finder.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace
{
// Each distance step is 5% longer than the last, because depth gets rougher further away.
const float kStep = std::log(1.05f);
// Points within this many steps of each other count as one obstacle.
constexpr int kWindow = 3;
// Part of a direction's level pixels that need a depth before it is called clear.
constexpr double kSeenShare = 0.5;
}  // namespace

bool CameraView::operator==(const CameraView & other) const
{
  return width == other.width && height == other.height && fx == other.fx && fy == other.fy &&
         cx == other.cx && cy == other.cy && mount == other.mount;
}

ObstacleFinder::ObstacleFinder(const ObstacleSettings & settings)
: settings_(settings), sector_(settings.sector_degrees * M_PI / 180.0),
  bins_(static_cast<int>(std::log(settings.max_range / settings.min_range) / kStep) + 1)
{
}

double ObstacleFinder::first_angle() const
{
  return center_ + (first_ + 0.5) * sector_;
}

int ObstacleFinder::sector_of(double angle) const
{
  return static_cast<int>(std::floor(std::remainder(angle - center_, 2 * M_PI) / sector_));
}

void ObstacleFinder::set_view(const CameraView & view)
{
  view_ = view;
  const auto & origin = view.mount.getOrigin();
  const auto forward = view.mount.getBasis().getColumn(2);
  center_ = std::round(std::atan2(forward.y(), forward.x()) / sector_) * sector_;

  // Where each pixel's line of sight is when it reaches max_range.
  std::vector<float> angles(
    static_cast<size_t>(view.width) * view.height, std::numeric_limits<float>::quiet_NaN());
  double lowest = std::numeric_limits<double>::infinity(), highest = -lowest;
  for (int v = 0; v < view.height; ++v) {
    for (int u = 0; u < view.width; ++u) {
      const auto ray = view.mount.getBasis() *
        tf2::Vector3((u - view.cx) / view.fx, (v - view.cy) / view.fy, 1.0);
      const auto point = origin + ray * (settings_.max_range / std::hypot(ray.x(), ray.y()));
      if (point.z() > settings_.height_above || point.z() < -settings_.height_below) {
        continue;
      }
      const double angle =
        std::remainder(std::atan2(point.y(), point.x()) - center_, 2 * M_PI);
      angles[static_cast<size_t>(v) * view.width + u] = angle;
      lowest = std::min(lowest, angle);
      highest = std::max(highest, angle);
    }
  }

  level_.assign(angles.size(), -1);
  directions_.clear();
  if (lowest < highest) {
    first_ = static_cast<int>(std::floor(lowest / sector_));
    directions_.resize(static_cast<int>(std::floor(highest / sector_)) - first_ + 1);
  }
  level_total_.assign(directions_.size(), 0);
  for (size_t i = 0; i < angles.size(); ++i) {
    if (!std::isnan(angles[i])) {
      level_[i] = static_cast<int16_t>(std::floor(angles[i] / sector_)) - first_;
      ++level_total_[level_[i]];
    }
  }
  // Allow one pixel of slack, or a direction that ends exactly at the edge would never count.
  const double slack = 1.0 / view.fx;
  whole_.resize(directions_.size());
  for (size_t i = 0; i < directions_.size(); ++i) {
    const double start = (first_ + static_cast<int>(i)) * sector_;
    whole_[i] = start >= lowest - slack && start + sector_ <= highest + slack;
  }
}

const std::vector<Direction> & ObstacleFinder::find(const DisparityView & disparity)
{
  const int sectors = static_cast<int>(directions_.size());
  histogram_.assign(static_cast<size_t>(sectors) * bins_, Bin());
  level_seen_.assign(sectors, 0);

  const auto & basis = view_.mount.getBasis();
  const auto & origin = view_.mount.getOrigin();
  const float ox = origin.x(), oy = origin.y(), oz = origin.z();
  const float right_x = basis[0][0], right_y = basis[1][0], right_z = basis[2][0];
  const float above = settings_.height_above, below = -settings_.height_below;
  const float near = settings_.min_range, far = settings_.max_range;
  const float focal_baseline = disparity.focal_baseline;

  for (int v = 0; v < view_.height && sectors > 0; ++v) {
    const auto * row = reinterpret_cast<const float *>(disparity.data + v * disparity.step);
    const int16_t * level = &level_[static_cast<size_t>(v) * view_.width];
    const auto row_ray = basis * tf2::Vector3(0, (v - view_.cy) / view_.fy, 1.0);
    const float row_x = row_ray.x(), row_y = row_ray.y(), row_z = row_ray.z();
    for (int u = 0; u < view_.width; ++u) {
      const float shift = row[u];
      if (!(shift >= disparity.min_disparity)) {
        continue;  // no match, or not a number
      }
      if (shift <= 0.0f) {
        if (level[u] >= 0) {
          ++level_seen_[level[u]];  // too far away to measure
        }
        continue;
      }
      const float depth = focal_baseline / shift;
      const float side = (u - static_cast<float>(view_.cx)) / static_cast<float>(view_.fx);
      const float z = oz + depth * (row_z + right_z * side);
      const bool at_height = z <= above && z >= below;
      if (!at_height && level[u] < 0) {
        continue;
      }
      const float x = ox + depth * (row_x + right_x * side);
      const float y = oy + depth * (row_y + right_y * side);
      const float range = std::sqrt(x * x + y * y);
      if (range < near) {
        continue;  // part of the drone, or too close to trust
      }
      if (level[u] >= 0) {
        ++level_seen_[level[u]];
      }
      if (!at_height || range > far) {
        continue;
      }
      const int sector = sector_of(std::atan2(y, x)) - first_;
      if (sector < 0 || sector >= sectors) {
        continue;
      }
      const int step = std::min(static_cast<int>(std::log(range / near) / kStep), bins_ - 1);
      auto & bin = histogram_[static_cast<size_t>(sector) * bins_ + step];
      ++bin.count;
      bin.range += range;
      bin.x += x;
      bin.y += y;
      bin.z += z;
    }
  }

  for (int sector = 0; sector < sectors; ++sector) {
    auto & direction = directions_[sector];
    direction = Direction();
    const Bin * bins = &histogram_[static_cast<size_t>(sector) * bins_];
    for (int last = 0; last < bins_; ++last) {
      Bin sum;
      for (int i = std::max(0, last - kWindow + 1); i <= last; ++i) {
        sum.count += bins[i].count;
        sum.range += bins[i].range;
        sum.x += bins[i].x;
        sum.y += bins[i].y;
        sum.z += bins[i].z;
      }
      if (sum.count >= settings_.min_points) {
        const float n = sum.count;
        direction = {
          Direction::State::Obstacle, sum.range / n, sum.x / n, sum.y / n, sum.z / n};
        break;
      }
    }
    if (direction.state == Direction::State::Unknown && whole_[sector] &&
      level_seen_[sector] > 0 && level_seen_[sector] >= kSeenShare * level_total_[sector])
    {
      direction.state = Direction::State::Clear;
    }
  }
  return directions_;
}
