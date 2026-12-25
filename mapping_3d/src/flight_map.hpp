#pragma once

#include <cstdint>
#include <map>
#include <string>
#include <vector>

#include <Eigen/Geometry>

struct MapPoint
{
  float x, y, z;
  uint8_t r, g, b;
};

// The whole flight as 3D points, in a limited number of points.
//
// SLAM remembers the flight as places. Each place keeps the points seen from it, relative to
// the drone, so when SLAM corrects a place's position its points move along.
class FlightMap
{
public:
  FlightMap(float voxel_size, size_t max_points);

  bool has(int id) const {return places_.count(id) > 0;}

  // "session" is SLAM's own map number. It starts a new one when it loses its position.
  void add(
    int id, int session, const Eigen::Isometry3f & pose, const std::vector<MapPoint> & points);

  // Applies SLAM's newest positions. Places that SLAM has dropped from its memory follow the
  // nearest place in the same session that it still knows. Returns true if the map changed.
  bool update_poses(const std::map<int, Eigen::Isometry3f> & poses);

  // One point for each occupied voxel, from the places connected to where the drone is now.
  std::vector<MapPoint> points() const;

  // Changes when the drone starts a map that is not connected to the one before.
  int group() const {return group_;}

  size_t place_count() const {return places_.size();}
  size_t stored_points() const {return stored_;}
  float voxel_size() const {return voxel_size_;}

private:
  // 8 bytes: centimetres from the drone, and 16-bit colour.
  struct Packed {int16_t x, y, z; uint16_t color;};
  struct Place
  {
    int session;
    Eigen::Isometry3f pose;  // where the drone was
    std::vector<Packed> points;
  };
  // A stored point and the voxel it falls in.
  struct Entry {uint64_t voxel; int32_t id; uint32_t index;};

  std::vector<Entry> occupied(bool current_group_only) const;
  void shrink();

  size_t max_points_;
  float voxel_size_;
  size_t stored_ = 0;
  int group_ = -1;
  std::map<int, Place> places_;
  std::map<int, int> group_of_session_;
};

// Writes a binary PLY file, which CloudCompare, MeshLab and Blender can open. The file appears
// only once it is complete. Throws std::runtime_error if it can't be written.
void write_ply(const std::string & path, const std::vector<MapPoint> & points);
