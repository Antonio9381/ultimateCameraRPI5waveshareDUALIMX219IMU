#include "known_people.hpp"

#include <algorithm>
#include <cctype>
#include <system_error>
#include <utility>

#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

namespace fs = std::filesystem;

namespace
{
constexpr int kLargestSide = 960;  // phone photos are shrunk to this
constexpr float kSmallestFace = 40;  // pixels, after shrinking
// Below this, a photo probably shows someone other than the person's other photos do.
constexpr float kSamePerson = 0.25f;

bool is_photo(const fs::path & path)
{
  std::string ending = path.extension().string();
  std::transform(ending.begin(), ending.end(), ending.begin(), [](unsigned char c) {
      return static_cast<char>(std::tolower(c));
    });
  return ending == ".jpg" || ending == ".jpeg" || ending == ".png";
}

std::optional<Look> read_photo(const fs::path & path, FaceModels & models, std::string & problem)
{
  try {
    cv::Mat photo = cv::imread(path.string(), cv::IMREAD_COLOR);
    if (photo.empty()) {
      problem = "it can't be opened";
      return std::nullopt;
    }
    const double scale = static_cast<double>(kLargestSide) / std::max(photo.cols, photo.rows);
    if (scale < 1) {
      cv::resize(photo, photo, {}, scale, scale, cv::INTER_AREA);
    }
    const auto face = only_face(models.find(photo, kSmallestFace), problem);
    if (face.empty()) {
      return std::nullopt;
    }
    return models.look(photo, face[0]);
  } catch (const cv::Exception & error) {
    problem = error.err;
    return std::nullopt;
  }
}
}  // namespace

bool KnownPeople::refresh(FaceModels & models, std::vector<std::string> & problems)
{
  // Files can appear and vanish while this runs, so errors skip a file instead of stopping.
  std::error_code error;
  std::map<std::string, std::map<std::string, Photo>> photos;
  bool changed = false;
  for (fs::directory_iterator person(folder_, error), end; !error && person != end;
    person.increment(error))
  {
    const std::string name = person->path().filename().string();
    std::error_code skip;
    if (name[0] == '.' || !person->is_directory(skip)) {
      continue;
    }
    if (name == "unknown") {
      if (!photos_.count(name)) {
        problems.push_back("The folder 'unknown' is ignored, because that name means a stranger");
      }
      photos[name];
      continue;
    }
    auto & old = photos_[name];
    auto & now = photos[name];
    for (fs::directory_iterator file(person->path(), skip); !skip && file != end;
      file.increment(skip))
    {
      const std::string file_name = file->path().filename().string();
      std::error_code gone;
      if (file_name[0] == '.' || !is_photo(file->path()) || !file->is_regular_file(gone)) {
        continue;
      }
      Photo photo{file->last_write_time(gone), 0, std::nullopt};
      if (!gone) {
        photo.size = file->file_size(gone);
      }
      if (gone) {
        continue;
      }
      const auto before = old.find(file_name);
      if (before != old.end() && before->second.changed == photo.changed &&
        before->second.size == photo.size)
      {
        photo.look = before->second.look;
      } else {
        std::string problem;
        photo.look = read_photo(file->path(), models, problem);
        if (!photo.look) {
          problems.push_back("Photo " + name + "/" + file_name + " is ignored: " + problem);
        }
        changed = true;
      }
      now.emplace(file_name, photo);
    }
    changed = changed || now.size() != old.size();
  }
  changed = changed || photos.size() != photos_.size();
  photos_ = std::move(photos);
  if (!changed) {
    return false;
  }

  people_.clear();
  for (const auto & [name, files] : photos_) {
    Look sum = Look::zeros();
    int count = 0;
    for (const auto & [file_name, photo] : files) {
      if (photo.look) {
        sum += *photo.look;
        ++count;
      }
    }
    if (count == 0) {
      continue;
    }
    for (const auto & [file_name, photo] : files) {
      if (count > 1 && photo.look &&
        photo.look->dot(normalized(sum - *photo.look)) < kSamePerson)
      {
        problems.push_back(
          "Photo " + name + "/" + file_name + " doesn't look like the other photos of " + name +
          ". Check that it shows the right person");
      }
    }
    people_.push_back({name, normalized(sum)});
  }
  return true;
}
