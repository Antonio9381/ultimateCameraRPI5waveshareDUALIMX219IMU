#pragma once

#include <chrono>
#include <string>
#include <vector>

#include "face_models.hpp"
#include "known_people.hpp"

struct Identity
{
  std::string name;  // empty when it isn't someone we know
  float score = 0;  // how much the face looks like the closest known person, from 0 to 1
};

// Follows each face from picture to picture. That has two uses: a name is only given after
// several looks agree, and a face that is already named needs few further looks, which are slow.
class FaceTracks
{
public:
  using Clock = std::chrono::steady_clock;

  struct Track
  {
    unsigned id;
    cv::Rect2f box;
    Clock::time_point seen;
    Clock::time_point looked;
    int looks = 0;
    Look sum = Look::zeros();  // newer looks count more
  };

  // Matches the faces in a new picture to the ones before. Returns each face's track number, in
  // the same order as `faces`, for use with at().
  std::vector<size_t> update(const std::vector<Face> & faces, Clock::time_point now);

  // Which of these faces to look at in this picture, most needed first.
  std::vector<size_t> to_look_at(
    const std::vector<size_t> & tracks, float smallest, Clock::time_point now) const;

  void add_look(size_t track, const Look & look, Clock::time_point now);

  Identity identify(size_t track, const std::vector<Person> & people, float threshold) const;

  const Track & at(size_t track) const {return tracks_[track];}

private:
  std::vector<Track> tracks_;
  unsigned next_id_ = 1;
};
