#include "face_tracks.hpp"

#include <algorithm>
#include <tuple>

namespace
{
using std::chrono::milliseconds;

constexpr float kOverlap = 0.25f;  // of two boxes, to count as the same face
constexpr milliseconds kForgetAfter(1000);
constexpr int kLooksNeeded = 3;  // before a name is given
constexpr milliseconds kLookAgainAfter(1000);  // once there are enough looks
constexpr size_t kLooksPerPicture = 2;  // keeps the time per picture limited in a crowd
constexpr float kOlderLooks = 0.8f;  // how much older looks count at each new one
constexpr float kSameFace = 0.3f;  // below this, another person has taken the face's place
constexpr float kAheadOfNext = 0.05f;  // a name must fit this much better than any other

float overlap(const cv::Rect2f & a, const cv::Rect2f & b)
{
  const float shared = (a & b).area();
  return shared / (a.area() + b.area() - shared);
}
}  // namespace

std::vector<size_t> FaceTracks::update(const std::vector<Face> & faces, Clock::time_point now)
{
  tracks_.erase(
    std::remove_if(tracks_.begin(), tracks_.end(), [&](const Track & track) {
      return now - track.seen > kForgetAfter;
    }), tracks_.end());

  std::vector<std::tuple<float, size_t, size_t>> pairs;  // overlap, face, track
  for (size_t face = 0; face < faces.size(); ++face) {
    for (size_t track = 0; track < tracks_.size(); ++track) {
      const float shared = overlap(faces[face].box, tracks_[track].box);
      if (shared >= kOverlap) {
        pairs.emplace_back(shared, face, track);
      }
    }
  }
  std::sort(pairs.rbegin(), pairs.rend());

  constexpr size_t none = static_cast<size_t>(-1);
  std::vector<size_t> result(faces.size(), none);
  std::vector<bool> taken(tracks_.size(), false);
  for (const auto & [shared, face, track] : pairs) {
    if (result[face] == none && !taken[track]) {
      result[face] = track;
      taken[track] = true;
    }
  }
  for (size_t face = 0; face < faces.size(); ++face) {
    if (result[face] == none) {
      result[face] = tracks_.size();
      tracks_.emplace_back();
      tracks_.back().id = next_id_++;
    }
    tracks_[result[face]].box = faces[face].box;
    tracks_[result[face]].seen = now;
  }
  return result;
}

std::vector<size_t> FaceTracks::to_look_at(
  const std::vector<size_t> & tracks, float smallest, Clock::time_point now) const
{
  std::vector<size_t> faces;
  for (size_t face = 0; face < tracks.size(); ++face) {
    const Track & track = tracks_[tracks[face]];
    if (track.box.width >= smallest &&
      (track.looks < kLooksNeeded || now - track.looked >= kLookAgainAfter))
    {
      faces.push_back(face);
    }
  }
  std::sort(faces.begin(), faces.end(), [&](size_t a, size_t b) {
      const Track & first = tracks_[tracks[a]], & second = tracks_[tracks[b]];
      // The one that has waited longest goes first, so nobody is left out in a crowd.
      return std::tie(first.looked, a) < std::tie(second.looked, b);
    });
  if (faces.size() > kLooksPerPicture) {
    faces.resize(kLooksPerPicture);
  }
  return faces;
}

void FaceTracks::add_look(size_t index, const Look & look, Clock::time_point now)
{
  Track & track = tracks_[index];
  if (track.looks > 0 && normalized(track.sum).dot(look) < kSameFace) {
    track.looks = 0;
    track.sum = Look::zeros();
    track.id = next_id_++;
  }
  track.sum = track.sum * kOlderLooks + look;
  track.looks = std::min(track.looks + 1, kLooksNeeded);
  track.looked = now;
}

Identity FaceTracks::identify(
  size_t index, const std::vector<Person> & people, float threshold) const
{
  const Track & track = tracks_[index];
  if (track.looks == 0) {
    return {};
  }
  const Look look = normalized(track.sum);
  const Person * closest = nullptr;
  float best = 0, next = 0;
  for (const Person & person : people) {
    const float score = look.dot(person.look);
    if (score > best) {
      next = best;
      best = score;
      closest = &person;
    } else {
      next = std::max(next, score);
    }
  }
  const bool sure = closest && track.looks >= kLooksNeeded && best >= threshold &&
    best - next >= kAheadOfNext;
  return {sure ? closest->name : "", std::min(best, 1.0f)};
}
