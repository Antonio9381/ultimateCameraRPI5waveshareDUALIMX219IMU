#include "flight_map.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <set>
#include <stdexcept>

namespace
{
constexpr float kUnit = 0.01f;           // metres per step of a stored coordinate
constexpr int kVoxelBits = 21;           // for each axis
constexpr int64_t kVoxelHalf = 1 << (kVoxelBits - 1);

uint64_t voxel_of(const Eigen::Vector3f & point, float size)
{
  uint64_t key = 0;
  for (int axis = 0; axis < 3; ++axis) {
    const auto step = static_cast<int64_t>(std::floor(point[axis] / size)) + kVoxelHalf;
    key = key << kVoxelBits | static_cast<uint64_t>(std::clamp<int64_t>(step, 0, 2 * kVoxelHalf - 1));
  }
  return key;
}

float voxel_center(uint64_t key, int axis, float size)
{
  const auto step = static_cast<int64_t>(key >> (kVoxelBits * (2 - axis)) & (2 * kVoxelHalf - 1));
  return (static_cast<float>(step - kVoxelHalf) + 0.5f) * size;
}
}  // namespace

FlightMap::FlightMap(float voxel_size, size_t max_points)
: max_points_(max_points), voxel_size_(voxel_size)
{
}

void FlightMap::add(
  int id, int session, const Eigen::Isometry3f & pose, const std::vector<MapPoint> & points)
{
  Place place{session, pose, {}};
  place.points.reserve(points.size());
  constexpr float kFurthest = INT16_MAX * kUnit;
  for (const auto & p : points) {
    // Written this way round so that "not a number" is refused too.
    if (!(std::abs(p.x) < kFurthest && std::abs(p.y) < kFurthest && std::abs(p.z) < kFurthest)) {
      continue;
    }
    place.points.push_back({
      static_cast<int16_t>(std::lround(p.x / kUnit)), static_cast<int16_t>(std::lround(p.y / kUnit)),
      static_cast<int16_t>(std::lround(p.z / kUnit)),
      static_cast<uint16_t>((p.r >> 3) << 11 | (p.g >> 2) << 5 | p.b >> 3)});
  }
  place.points.shrink_to_fit();
  group_of_session_.emplace(session, session);
  if (const auto old = places_.find(id); old != places_.end()) {
    stored_ -= old->second.points.size();
  }
  stored_ += place.points.size();
  places_.insert_or_assign(id, std::move(place));
}

bool FlightMap::update_poses(const std::map<int, Eigen::Isometry3f> & poses)
{
  // Sessions that share one graph are connected, so they belong on one map.
  std::set<int> groups;
  for (const auto & [id, pose] : poses) {
    if (const auto place = places_.find(id); place != places_.end()) {
      groups.insert(group_of_session_[place->second.session]);
    }
  }
  if (groups.empty()) {
    return false;
  }
  bool changed = false;
  const int group = *groups.begin();
  for (auto & [session, its_group] : group_of_session_) {
    if (groups.count(its_group) && its_group != group) {
      its_group = group;
      changed = true;
    }
  }
  if (group_ != group) {
    group_ = group;
    changed = true;
  }

  // How far each known place moves. Dropped places in the same session use the nearest one.
  std::map<int, std::map<int, Eigen::Isometry3f>> moves;  // session > id > move
  for (const auto & [id, pose] : poses) {
    const auto found = places_.find(id);
    if (found == places_.end()) {
      continue;
    }
    auto & place = found->second;
    const Eigen::Isometry3f move = pose * place.pose.inverse();
    moves[place.session].emplace(id, move);
    changed |= !move.isApprox(Eigen::Isometry3f::Identity(), 1e-3f);
    place.pose = pose;
  }
  for (auto & [id, place] : places_) {
    const auto session = moves.find(place.session);
    if (poses.count(id) || session == moves.end()) {
      continue;
    }
    auto nearest = session->second.lower_bound(id);
    if (nearest == session->second.end() ||
      (nearest != session->second.begin() && id - std::prev(nearest)->first < nearest->first - id))
    {
      --nearest;
    }
    place.pose = nearest->second * place.pose;
    // Many small moves would slowly bend the rotation.
    place.pose.linear() = Eigen::Quaternionf(place.pose.linear()).normalized().toRotationMatrix();
  }
  if (stored_ > max_points_) {
    shrink();
    changed = true;
  }
  return changed;
}

std::vector<FlightMap::Entry> FlightMap::occupied(bool current_group_only) const
{
  std::vector<Entry> entries;
  entries.reserve(stored_);
  for (const auto & [id, place] : places_) {
    if (current_group_only && group_of_session_.at(place.session) != group_) {
      continue;
    }
    for (uint32_t i = 0; i < place.points.size(); ++i) {
      const auto & p = place.points[i];
      const Eigen::Vector3f local(p.x * kUnit, p.y * kUnit, p.z * kUnit);
      entries.push_back({voxel_of(place.pose * local, voxel_size_), id, i});
    }
  }
  // The newest place comes first in each voxel, because it shows how things look now.
  std::sort(entries.begin(), entries.end(), [](const Entry & a, const Entry & b) {
      return a.voxel != b.voxel ? a.voxel < b.voxel : a.id != b.id ? a.id > b.id : a.index < b.index;
    });
  return entries;
}

void FlightMap::shrink()
{
  // Drops points that share a voxel. If that isn't enough, the voxels grow until it is. Going
  // well below the limit leaves room, so this doesn't run again straight away.
  while (true) {
    auto entries = occupied(false);
    // Unconnected maps can overlap by chance, so a voxel is only shared within one group.
    const auto group = [this](const Entry & e) {
        return group_of_session_.at(places_.at(e.id).session);
      };
    std::map<int, std::vector<Packed>> kept;
    uint64_t voxel = 0;
    std::set<int> groups;
    size_t total = 0;
    for (const auto & entry : entries) {
      if (groups.empty() || entry.voxel != voxel) {
        voxel = entry.voxel;
        groups.clear();
      }
      if (groups.insert(group(entry)).second) {
        kept[entry.id].push_back(places_.at(entry.id).points[entry.index]);
        ++total;
      }
    }
    entries = {};
    for (auto & [id, place] : places_) {
      place.points = std::move(kept[id]);
      place.points.shrink_to_fit();
    }
    stored_ = total;
    if (total <= max_points_ * 3 / 4) {
      return;
    }
    voxel_size_ *= 1.25f;
  }
}

std::vector<MapPoint> FlightMap::points() const
{
  std::vector<MapPoint> result;
  const auto entries = occupied(true);
  for (size_t i = 0; i < entries.size(); ++i) {
    if (i > 0 && entries[i].voxel == entries[i - 1].voxel) {
      continue;
    }
    const uint16_t color = places_.at(entries[i].id).points[entries[i].index].color;
    const auto widen = [](int value, int bits) {
        return static_cast<uint8_t>(value * 255 / ((1 << bits) - 1));
      };
    result.push_back({
      voxel_center(entries[i].voxel, 0, voxel_size_), voxel_center(entries[i].voxel, 1, voxel_size_),
      voxel_center(entries[i].voxel, 2, voxel_size_),
      widen(color >> 11, 5), widen(color >> 5 & 63, 6), widen(color & 31, 5)});
  }
  return result;
}

void write_ply(const std::string & path, const std::vector<MapPoint> & points)
{
  const std::string temporary = path + ".part";
  {
    std::ofstream file(temporary, std::ios::binary);
    file << "ply\nformat binary_little_endian 1.0\ncomment Units are metres. z is up.\n"
         << "element vertex " << points.size() << "\n"
         << "property float x\nproperty float y\nproperty float z\n"
         << "property uchar red\nproperty uchar green\nproperty uchar blue\nend_header\n";
    for (const auto & point : points) {
      char bytes[15];
      std::memcpy(bytes, &point.x, 4);
      std::memcpy(bytes + 4, &point.y, 4);
      std::memcpy(bytes + 8, &point.z, 4);
      bytes[12] = static_cast<char>(point.r);
      bytes[13] = static_cast<char>(point.g);
      bytes[14] = static_cast<char>(point.b);
      file.write(bytes, sizeof(bytes));
    }
    file.close();
    if (!file) {
      std::error_code ignored;
      std::filesystem::remove(temporary, ignored);
      throw std::runtime_error("cannot write " + temporary);
    }
  }
  std::error_code error;
  std::filesystem::rename(temporary, path, error);
  if (error) {
    throw std::runtime_error("cannot write " + path + ": " + error.message());
  }
}
