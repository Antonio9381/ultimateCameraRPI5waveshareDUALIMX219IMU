#pragma once

#include <cstdint>
#include <vector>

#include <tf2/LinearMath/Transform.h>

struct ObstacleSettings
{
  double min_range = 0.2;        // metres from the drone's centre, along the ground
  double max_range = 5.0;
  double sector_degrees = 5.0;   // width of one direction
  double height_above = 0.3;     // metres above and below the drone's centre that count
  double height_below = 0.3;
  int min_points = 40;           // depth pixels that must agree before it is an obstacle
};

// The left camera after straightening, and where it sits on the drone.
struct CameraView
{
  int width = 0, height = 0;
  double fx = 0, fy = 0, cx = 0, cy = 0;
  tf2::Transform mount;          // from the camera's optical frame to the drone

  bool operator==(const CameraView & other) const;
};

struct DisparityView
{
  const uint8_t * data = nullptr;  // rows of 32-bit floats
  size_t step = 0;                 // bytes per row
  double focal_baseline = 0;       // distance in metres = focal_baseline / disparity
  float min_disparity = 0;         // anything lower means "no match found"
};

struct Direction
{
  enum class State {Unknown, Clear, Obstacle};
  State state = State::Unknown;
  float range = 0;                 // metres from the drone's centre, along the ground
  float x = 0, y = 0, z = 0;       // where the obstacle is, seen from the drone's centre
};

// Splits the view into directions and finds the nearest obstacle in each one. Everything is
// measured from the drone's centre: x is forward, y is left and z is up.
class ObstacleFinder
{
public:
  explicit ObstacleFinder(const ObstacleSettings & settings);

  // Works out which direction each pixel looks in. Only needed when the view changes.
  void set_view(const CameraView & view);

  // Directions from right to left. Empty when the camera sees nothing at the drone's height.
  const std::vector<Direction> & find(const DisparityView & disparity);

  double first_angle() const;      // middle of the first direction, radians, left is positive
  double sector_angle() const {return sector_;}

private:
  struct Bin {int count = 0; float range = 0, x = 0, y = 0, z = 0;};

  int sector_of(double angle) const;

  ObstacleSettings settings_;
  double sector_;
  int bins_;                       // distance steps in each direction
  CameraView view_;
  double center_ = 0;              // angle the camera faces
  int first_ = 0;                  // number of the first sector, counted from center_
  // For each pixel that looks along the drone's height all the way to max_range, its
  // direction. -1 for the others.
  std::vector<int16_t> level_;
  std::vector<int> level_total_;
  std::vector<bool> whole_;        // false for a direction that is partly out of view
  std::vector<Bin> histogram_;
  std::vector<int> level_seen_;
  std::vector<Direction> directions_;
};
