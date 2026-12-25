#pragma once

#include <string>
#include <vector>

#include <opencv2/core.hpp>

namespace drone_camera
{
struct Observation
{
  cv::Rect2f box;
  std::string name;
  float score = 0;
};

// Position and speed along one direction, updated with a Kalman filter.
struct Motion
{
  double position = 0, speed = 0;
  double pp = 0, ps = 0, ss = 0;  // how uncertain they are

  void predict(double seconds, double acceleration);
  void correct(double measured, double noise);
};

struct Track
{
  int id = 0;  // 0 until it has been seen often enough to count
  std::string name;
  float score = 0;
  Motion x, y;  // centre
  double width = 0, height = 0;
  int times_seen = 0;
  double last_seen = 0;
  bool seen_now = false;

  double size() const {return (width + height) / 2;}
  cv::Rect2f box() const;
};

// Gives each object a number that stays the same from picture to picture.
class Tracker
{
public:
  explicit Tracker(double lost_time)
  : lost_time_(lost_time) {}

  // Times are in seconds and should increase. Going back in time starts again.
  void update(const std::vector<Observation> & observations, double time);

  const std::vector<Track> & tracks() const {return tracks_;}

private:
  double lost_time_;
  double time_ = -1;
  int next_id_ = 1;
  std::vector<Track> tracks_;
};
}  // namespace drone_camera
