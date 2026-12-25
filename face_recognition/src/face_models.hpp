#pragma once

#include <string>
#include <vector>

#include <opencv2/core.hpp>
#include <opencv2/objdetect/face.hpp>

// What a face looks like, as 128 numbers of length 1. The dot product of two of them says how
// alike the faces are: near 1 for the same picture, near 0 for different people.
using Look = cv::Matx<float, 1, 128>;

// Scales the numbers back to length 1, after adding several looks together.
Look normalized(const Look & look);

struct Face
{
  cv::Rect2f box;  // pixels
  cv::Mat row;  // the detector's own result, which look() needs to straighten the face
};

// Finds faces and turns them into looks. Not safe to use from two threads at once.
class FaceModels
{
public:
  // Loads the models that were installed with this package.
  FaceModels();

  // Finds faces at least about `smallest` pixels wide, largest first. A larger number is faster,
  // because the picture is shrunk to match.
  std::vector<Face> find(const cv::Mat & bgr, float smallest);

  Look look(const cv::Mat & bgr, const Face & face);

private:
  cv::Ptr<cv::FaceDetectorYN> detector_;
  cv::Ptr<cv::FaceRecognizerSF> recognizer_;
};

// The one face a photo is about. Empty when there is none, or when a second face is nearly as
// large. `problem` then says why.
std::vector<Face> only_face(const std::vector<Face> & faces, std::string & problem);
