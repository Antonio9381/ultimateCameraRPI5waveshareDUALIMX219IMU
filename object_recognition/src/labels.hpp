#pragma once

#include <algorithm>
#include <array>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace drone_camera
{
// The names the model was trained on (COCO), in the order of its answers. Empty ones are unused.
inline constexpr std::array<const char *, 90> kLabels = {
  "person", "bicycle", "car", "motorcycle", "airplane", "bus", "train", "truck", "boat",
  "traffic light", "fire hydrant", "", "stop sign", "parking meter", "bench", "bird", "cat",
  "dog", "horse", "sheep", "cow", "elephant", "bear", "zebra", "giraffe", "", "backpack",
  "umbrella", "", "", "handbag", "tie", "suitcase", "frisbee", "skis", "snowboard",
  "sports ball", "kite", "baseball bat", "baseball glove", "skateboard", "surfboard",
  "tennis racket", "bottle", "", "wine glass", "cup", "fork", "knife", "spoon", "bowl",
  "banana", "apple", "sandwich", "orange", "broccoli", "carrot", "hot dog", "pizza", "donut",
  "cake", "chair", "couch", "potted plant", "bed", "", "dining table", "", "", "toilet", "",
  "tv", "laptop", "mouse", "remote", "keyboard", "cell phone", "microwave", "oven", "toaster",
  "sink", "refrigerator", "", "book", "clock", "vase", "scissors", "teddy bear", "hair drier",
  "toothbrush"};

// Turns "person, dog" into its names. "all" gives an empty list. Throws when a name is unknown.
inline std::vector<std::string> parse_objects(const std::string & text)
{
  std::vector<std::string> names;
  std::istringstream parts(text);
  for (std::string part; std::getline(parts, part, ','); ) {
    const auto first = part.find_first_not_of(" \t");
    if (first == std::string::npos) {
      continue;
    }
    names.push_back(part.substr(first, part.find_last_not_of(" \t") - first + 1));
  }
  if (names.size() == 1 && names[0] == "all") {
    return {};
  }
  std::string known;
  for (const std::string label : kLabels) {
    if (!label.empty()) {
      known += (known.empty() ? "" : ", ") + label;
    }
  }
  if (names.empty()) {
    throw std::invalid_argument("objects is empty. Use all, or names from: " + known);
  }
  for (const auto & name : names) {
    if (std::find(kLabels.begin(), kLabels.end(), name) == kLabels.end()) {
      throw std::invalid_argument(
              "objects has the unknown name '" + name + "'. Use all, or names from: " + known);
    }
  }
  return names;
}
}  // namespace drone_camera
