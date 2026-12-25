// The models and the steps around them follow Google's MediaPipe hand gesture recogniser.

#include "recognizer.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <iterator>
#include <utility>

#include <onnxruntime_cxx_api.h>
#include <opencv2/imgproc.hpp>

namespace drone_camera
{
namespace
{
constexpr int kPalmInput = 192;  // width and height of the picture each model takes
constexpr int kHandInput = 224;
constexpr float kPalmScore = 0.5f;  // lowest scores that count as a palm, and as a hand
constexpr float kHandScore = 0.5f;
constexpr float kSameHand = 0.3f;  // overlap from which two results are the same hand

// In the order of the gesture model's answers.
constexpr const char * kGestures[] = {
  "none", "closed_fist", "open_palm", "pointing_up", "thumb_down", "thumb_up", "victory",
  "i_love_you"};

float overlap(const cv::Rect2f & a, const cv::Rect2f & b)
{
  const float shared = (a & b).area();
  const float total = a.area() + b.area() - shared;
  return total > 0 ? shared / total : 0;
}

// Angle that a hand is turned by, in degrees. 0 is fingers up.
float turn(cv::Point2f wrist, cv::Point2f fingers)
{
  const cv::Point2f up = fingers - wrist;
  return static_cast<float>(std::atan2(up.x, -up.y) * 180 / CV_PI);
}

cv::Point2f rotate(cv::Point2f point, float degrees)
{
  const float angle = static_cast<float>(degrees * CV_PI / 180);
  const float c = std::cos(angle), s = std::sin(angle);
  return {point.x * c - point.y * s, point.x * s + point.y * c};
}

// The parts of the picture to search, one per picture. Small, distant hands are lost when the
// whole picture is shrunk to the model's size, so smaller parts get their turn as well.
cv::Rect search_area(cv::Size size, size_t step)
{
  // The whole picture (-1) comes round twice as often, because near hands are the usual case.
  constexpr int order[] = {-1, 1, 4, 0, -1, 2, 3, 5};
  const int part = order[step % std::size(order)];
  const int side = std::min((std::max(size.width, size.height) + 1) / 2,
      std::min(size.width, size.height));
  if (part < 0) {
    return {0, 0, size.width, size.height};
  }
  return {(size.width - side) * (part % 3) / 2, (size.height - side) * (part / 3), side, side};
}
}  // namespace

struct Recognizer::Models
{
  struct Landmarks
  {
    std::array<cv::Point3f, 21> picture;  // pixels
    std::array<cv::Point3f, 21> world;  // metres, from the middle of the hand
    float right = 0;  // how sure the model is that it's a right hand
  };

  explicit Models(const std::string & folder)
  : options(make_options()),
    palm(env, (folder + "/palm_detection.onnx").c_str(), options),
    hand(env, (folder + "/hand_landmarks.onnx").c_str(), options),
    gesture(env, (folder + "/gesture.onnx").c_str(), options)
  {
    // One row per place the palm model looks, in the order of its answers.
    for (const auto & [cells, per_cell] : {std::pair{24, 2}, std::pair{12, 6}}) {
      for (int y = 0; y < cells; ++y) {
        for (int x = 0; x < cells; ++x) {
          anchors.insert(
            anchors.end(), per_cell,
            cv::Point2f(x + 0.5f, y + 0.5f) * (static_cast<float>(kPalmInput) / cells));
        }
      }
    }
  }

  static Ort::SessionOptions make_options()
  {
    Ort::SessionOptions options;
    options.SetIntraOpNumThreads(1);  // leaves the other cores to the rest of the drone
    return options;
  }

  Ort::Value tensor(const float * data, std::initializer_list<int64_t> shape) const
  {
    int64_t count = 1;
    for (const int64_t size : shape) {
      count *= size;
    }
    return Ort::Value::CreateTensor<float>(
      memory, const_cast<float *>(data), count, shape.begin(), shape.size());
  }

  // Runs a picture model on the part of the picture that `to_input` maps to the model's input.
  std::vector<Ort::Value> run(
    Ort::Session & model, const cv::Mat & picture, const cv::Matx23f & to_input, int size,
    const std::vector<const char *> & outputs)
  {
    cv::warpAffine(
      picture, crop, to_input, {size, size}, cv::INTER_LINEAR, cv::BORDER_CONSTANT);
    cv::cvtColor(crop, crop, cv::COLOR_BGR2RGB);
    crop.convertTo(input, CV_32FC3, 1.0 / 255);
    const Ort::Value value = tensor(input.ptr<float>(), {1, size, size, 3});
    const char * name = "input_1";
    return model.Run({}, &name, &value, 1, outputs.data(), outputs.size());
  }

  // Returns the area around each hand in part of the picture, best first.
  std::vector<cv::RotatedRect> find_palms(const cv::Mat & picture, const cv::Rect & area)
  {
    const cv::Mat part = picture(area);
    const float scale = static_cast<float>(kPalmInput) / std::max(part.cols, part.rows);
    // Shrinking properly first keeps small hands from breaking up into dots.
    cv::Mat small;
    cv::resize(part, small, {}, scale, scale, cv::INTER_AREA);
    const cv::Point2f margin(
      std::floor((kPalmInput - small.cols) / 2.0f), std::floor((kPalmInput - small.rows) / 2.0f));
    const auto results = run(
      palm, small, {1, 0, margin.x, 0, 1, margin.y}, kPalmInput, {"Identity", "Identity_1"});
    const float * boxes = results[0].GetTensorData<float>();  // 18 numbers per place
    const float * scores = results[1].GetTensorData<float>();

    static const float lowest = std::log(kPalmScore / (1 - kPalmScore));
    std::vector<size_t> found;
    for (size_t i = 0; i < anchors.size(); ++i) {
      if (scores[i] > lowest) {
        found.push_back(i);
      }
    }
    std::sort(found.begin(), found.end(), [&](size_t a, size_t b) {return scores[a] > scores[b];});

    std::vector<cv::Rect2f> kept;
    std::vector<cv::RotatedRect> hands;
    for (const size_t i : found) {
      const float * box = boxes + i * 18;
      const cv::Point2f center = anchors[i] + cv::Point2f(box[0], box[1]);
      const cv::Rect2f palm_box(
        center.x - box[2] / 2, center.y - box[3] / 2, box[2], box[3]);
      if (std::any_of(kept.begin(), kept.end(), [&](const cv::Rect2f & other) {
          return overlap(palm_box, other) > kSameHand;
        }))
      {
        continue;
      }
      kept.push_back(palm_box);
      // Points 0 and 2 are the wrist and the base of the middle finger.
      const float angle = turn({box[4], box[5]}, {box[8], box[9]});
      const float side = std::max(box[2], box[3]);
      // The model finds the palm only, so move towards the fingers and make room for them.
      const cv::Point2f middle = center + rotate({0, -0.5f * box[3]}, angle);
      hands.emplace_back(
        (middle - margin) / scale + cv::Point2f(area.tl()),
        cv::Size2f(side, side) * (2.6f / scale), angle);
    }
    return hands;
  }

  // Finds the joints of the hand in an area. Returns false when there is no hand.
  bool find_joints(const cv::Mat & picture, const cv::RotatedRect & area, Landmarks & found)
  {
    const float scale = kHandInput / area.size.width;
    const cv::Point2f x = rotate({1, 0}, area.angle) * scale;  // the hand's own axes
    const cv::Point2f y = rotate({0, 1}, area.angle) * scale;
    constexpr float half = kHandInput / 2.0f;
    const auto results = run(
      hand, picture,
      {x.x, x.y, half - x.dot(area.center), y.x, y.y, half - y.dot(area.center)}, kHandInput,
      {"Identity", "Identity_1", "Identity_2", "Identity_3"});
    if (results[1].GetTensorData<float>()[0] < kHandScore) {
      return false;
    }
    found.right = results[2].GetTensorData<float>()[0];
    const float * joints = results[0].GetTensorData<float>();
    const float * world = results[3].GetTensorData<float>();
    for (int i = 0; i < 21; ++i, joints += 3, world += 3) {
      const cv::Point2f at =
        area.center + rotate({joints[0] - half, joints[1] - half}, area.angle) / scale;
      found.picture[i] = {at.x, at.y, joints[2] / scale};
      const cv::Point2f turned = rotate({world[0], world[1]}, area.angle);
      found.world[i] = {turned.x, turned.y, world[2]};
    }
    return true;
  }

  void name_gesture(const Landmarks & joints, Hand & result)
  {
    const auto from_wrist = [](std::array<cv::Point3f, 21> points) {
        const cv::Point3f wrist = points[0];
        cv::Point3f low = wrist, high = wrist;
        for (const auto & point : points) {
          low = {std::min(low.x, point.x), std::min(low.y, point.y), 0};
          high = {std::max(high.x, point.x), std::max(high.y, point.y), 0};
        }
        const float size = std::max({high.x - low.x, high.y - low.y, 1e-5f});
        for (auto & point : points) {
          point = (point - wrist) / size;
        }
        return points;
      };
    const auto picture = from_wrist(joints.picture);
    const auto world = from_wrist(joints.world);
    const char * names[] = {"e_hand", "e_handedness", "e_world_hand"};
    const Ort::Value inputs[] = {
      tensor(&picture[0].x, {1, 21, 3}), tensor(&joints.right, {1, 1}),
      tensor(&world[0].x, {1, 21, 3})};
    const char * output = "c_Identity";
    const auto results = gesture.Run({}, names, inputs, 3, &output, 1);
    const float * scores = results[0].GetTensorData<float>();
    const auto best = std::max_element(scores, scores + std::size(kGestures)) - scores;
    result.gesture = kGestures[best];
    result.score = scores[best];
  }

  Ort::Env env{ORT_LOGGING_LEVEL_WARNING, "gesture_recognition"};
  Ort::MemoryInfo memory = Ort::MemoryInfo::CreateCpu(OrtArenaAllocator, OrtMemTypeDefault);
  Ort::SessionOptions options;
  Ort::Session palm, hand, gesture;
  std::vector<cv::Point2f> anchors;
  cv::Mat crop, input;  // kept so they aren't made again for every picture
};

namespace
{
// Where to look for the same hand in the next picture.
cv::RotatedRect area_around(const std::array<cv::Point2f, 21> & points)
{
  const cv::Point2f fingers = (points[6] + points[14]) / 4 + points[10] / 2;
  const float angle = turn(points[0], fingers);
  std::vector<cv::Point2f> upright;
  for (const int i : {0, 1, 2, 3, 5, 6, 9, 10, 13, 14, 17, 18}) {  // all but the fingertips
    upright.push_back(rotate(points[i], -angle));
  }
  float left = upright[0].x, right = left, top = upright[0].y, bottom = top;
  for (const auto & point : upright) {
    left = std::min(left, point.x);
    right = std::max(right, point.x);
    top = std::min(top, point.y);
    bottom = std::max(bottom, point.y);
  }
  const float height = bottom - top;
  const cv::Point2f center((left + right) / 2, (top + bottom) / 2 - 0.1f * height);
  const float side = 2 * std::max(right - left, height);
  return {rotate(center, angle), {side, side}, angle};
}
}  // namespace

Recognizer::Recognizer(const std::string & model_folder, int max_hands)
: models_(std::make_unique<Models>(model_folder)), max_hands_(max_hands)
{
}

Recognizer::~Recognizer() = default;

std::vector<Hand> Recognizer::recognize(const cv::Mat & picture)
{
  std::vector<Hand> hands;
  std::vector<cv::Rect2f> boxes;
  const auto look_in = [&](const std::vector<cv::RotatedRect> & areas) {
      for (const auto & area : areas) {
        Models::Landmarks joints;
        if (hands.size() == max_hands_ || !(area.size.width >= 1) ||
          !models_->find_joints(picture, area, joints))
        {
          continue;
        }
        Hand hand;
        for (size_t i = 0; i < hand.points.size(); ++i) {
          hand.points[i] = {joints.picture[i].x, joints.picture[i].y};
        }
        const std::vector<cv::Point2f> points(hand.points.begin(), hand.points.end());
        const cv::Rect2f box = cv::boundingRect(points);
        if (std::any_of(boxes.begin(), boxes.end(), [&](const cv::Rect2f & other) {
            return overlap(box, other) > kSameHand;
          }))
        {
          continue;  // already have this hand
        }
        models_->name_gesture(joints, hand);
        boxes.push_back(box);
        hands.push_back(std::move(hand));
      }
    };
  look_in(followed_);
  if (hands.size() < max_hands_) {
    look_in(models_->find_palms(picture, search_area(picture.size(), search_step_++)));
  }

  followed_.clear();
  for (const auto & hand : hands) {
    followed_.push_back(area_around(hand.points));
  }
  const auto size = [](const Hand & hand) {
      const std::vector<cv::Point2f> points(hand.points.begin(), hand.points.end());
      return cv::boundingRect(points).area();
    };
  std::sort(hands.begin(), hands.end(), [&](const Hand & a, const Hand & b) {
      return size(a) > size(b);
    });
  return hands;
}
}  // namespace drone_camera
