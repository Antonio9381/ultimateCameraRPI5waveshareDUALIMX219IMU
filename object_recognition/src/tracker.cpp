#include "tracker.hpp"

#include <algorithm>
#include <cmath>
#include <tuple>

namespace drone_camera
{
namespace
{
// Sizes are relative to the object's own size, so near and far objects behave the same.
constexpr double kAcceleration = 4.0;  // object sizes per second, per second
constexpr double kNoise = 0.05;        // how much a box jumps around by itself
constexpr double kFarthest = 1.0;      // furthest a match may be from where it was expected
constexpr double kResize = 0.5;        // how quickly the size follows the newest box
constexpr int kTimesToCount = 3;       // pictures in a row before an object gets a number

// How unlikely it is that this is the same object. Above kFarthest means it isn't.
double difference(const Track & track, const Observation & observation)
{
  const auto & box = observation.box;
  const double size = (track.size() + (box.width + box.height) / 2) / 2;
  const double distance = std::hypot(
    box.x + box.width / 2 - track.x.position, box.y + box.height / 2 - track.y.position) / size;
  const double resize = std::abs(std::log(track.width * track.height / box.area())) / 2;
  return distance + resize;
}
}  // namespace

void Motion::predict(double seconds, double acceleration)
{
  position += speed * seconds;
  const double q = acceleration * acceleration;
  const double t2 = seconds * seconds;
  pp += 2 * seconds * ps + t2 * ss + q * t2 * t2 / 4;
  ps += seconds * ss + q * t2 * seconds / 2;
  ss += q * t2;
}

void Motion::correct(double measured, double noise)
{
  const double total = pp + noise * noise;
  const double gain_position = pp / total, gain_speed = ps / total;
  const double error = measured - position;
  position += gain_position * error;
  speed += gain_speed * error;
  ss -= gain_speed * ps;
  ps -= gain_speed * pp;
  pp -= gain_position * pp;
}

cv::Rect2f Track::box() const
{
  return cv::Rect2f(
    static_cast<float>(x.position - width / 2), static_cast<float>(y.position - height / 2),
    static_cast<float>(width), static_cast<float>(height));
}

void Tracker::update(const std::vector<Observation> & observations, double time)
{
  if (time < time_) {
    tracks_.clear();
  }
  const double seconds = tracks_.empty() ? 0.0 : time - time_;
  time_ = time;
  for (auto & track : tracks_) {
    track.x.predict(seconds, kAcceleration * track.size());
    track.y.predict(seconds, kAcceleration * track.size());
    track.seen_now = false;
  }

  // Take the closest pairs first.
  std::vector<std::tuple<double, size_t, size_t>> pairs;
  for (size_t t = 0; t < tracks_.size(); ++t) {
    for (size_t o = 0; o < observations.size(); ++o) {
      if (tracks_[t].name != observations[o].name || observations[o].box.area() <= 0) {
        continue;
      }
      const double value = difference(tracks_[t], observations[o]);
      if (value < kFarthest) {
        pairs.emplace_back(value, t, o);
      }
    }
  }
  std::sort(pairs.begin(), pairs.end());
  std::vector<bool> used(observations.size(), false);
  for (const auto & [value, t, o] : pairs) {
    auto & track = tracks_[t];
    if (track.seen_now || used[o]) {
      continue;
    }
    used[o] = true;
    const auto & box = observations[o].box;
    track.x.correct(box.x + box.width / 2, kNoise * track.size());
    track.y.correct(box.y + box.height / 2, kNoise * track.size());
    track.width += kResize * (box.width - track.width);
    track.height += kResize * (box.height - track.height);
    track.score = observations[o].score;
    track.last_seen = time;
    track.seen_now = true;
    ++track.times_seen;
    if (track.id == 0 && track.times_seen >= kTimesToCount) {
      track.id = next_id_++;
    }
  }

  tracks_.erase(
    std::remove_if(
      tracks_.begin(), tracks_.end(), [&](const Track & track) {
        return !track.seen_now && (track.id == 0 || time - track.last_seen > lost_time_);
      }), tracks_.end());

  for (size_t o = 0; o < observations.size(); ++o) {
    const auto & box = observations[o].box;
    if (used[o] || box.area() <= 0) {
      continue;
    }
    Track track;
    track.name = observations[o].name;
    track.score = observations[o].score;
    track.width = box.width;
    track.height = box.height;
    const double noise = kNoise * track.size();
    track.x.position = box.x + box.width / 2;
    track.y.position = box.y + box.height / 2;
    track.x.pp = track.y.pp = noise * noise;
    track.x.ss = track.y.ss = track.size() * track.size();  // may already be moving
    track.times_seen = 1;
    track.last_seen = time;
    track.seen_now = true;
    tracks_.push_back(track);
  }
}
}  // namespace drone_camera
