#pragma once

#include <cstdint>
#include <filesystem>
#include <map>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "face_models.hpp"

struct Person
{
  std::string name;
  Look look;  // the average of the person's photos
};

// The people in a folder that holds one folder of photos per person, named after them. Only the
// photos are stored. What is worked out from them stays in memory, so deleting a person's folder
// removes everything about them.
class KnownPeople
{
public:
  explicit KnownPeople(std::filesystem::path folder)
  : folder_(std::move(folder)) {}

  // Reads what is new since the last call. Returns whether anything changed, and adds a message
  // to `problems` for each new photo that can't be used.
  bool refresh(FaceModels & models, std::vector<std::string> & problems);

  const std::vector<Person> & people() const {return people_;}

private:
  struct Photo
  {
    std::filesystem::file_time_type changed;
    std::uintmax_t size;
    std::optional<Look> look;  // empty when the photo can't be used
  };

  std::filesystem::path folder_;
  std::map<std::string, std::map<std::string, Photo>> photos_;  // person, then file name
  std::vector<Person> people_;
};
