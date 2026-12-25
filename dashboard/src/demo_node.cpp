// Publishes made-up pictures, depth and SLAM data on the same topics as the real camera,
// so the dashboard can be tried without a drone:
//   ros2 run drone_camera_dashboard demo_node

#include <chrono>
#include <cmath>
#include <memory>
#include <string>
#include <vector>

#include <cv_bridge/cv_bridge.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <opencv2/imgproc.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <stereo_msgs/msg/disparity_image.hpp>
#include <tf2_ros/transform_broadcaster.h>

namespace
{
constexpr int kWidth = 640;
constexpr int kHeight = 480;
constexpr double kFocal = 430.0;     // pixels, close to the IMX219-83 at this size
constexpr double kBaseline = 0.06;   // metres between the lenses
constexpr double kMapCell = 0.05;    // metres
constexpr int kMapSize = 200;        // cells
}  // namespace

class Demo : public rclcpp::Node
{
public:
  Demo()
  : Node("demo"), broadcaster_(this), left_(this, "left"), right_(this, "right"),
    texture_(kHeight, kWidth, CV_8UC3)
  {
    const double fps = declare_parameter("fps", 15.0);
    disparity_ = create_publisher<stereo_msgs::msg::DisparityImage>("/stereo/disparity", 1);
    odometry_ = create_publisher<nav_msgs::msg::Odometry>("/rtabmap/odom", 1);
    map_ = create_publisher<nav_msgs::msg::OccupancyGrid>(
      "/rtabmap/map", rclcpp::QoS(1).transient_local());
    cloud_ = create_publisher<sensor_msgs::msg::PointCloud2>(
      "/rtabmap/cloud_map", rclcpp::QoS(1).transient_local());
    straightened_ = create_publisher<sensor_msgs::msg::Image>("/stereo/left/image_rect_color", 1);
    cells_.assign(kMapSize * kMapSize, -1);

    cv::RNG random(7);
    cv::Mat small(kHeight / 8, kWidth / 8, CV_8UC3);
    random.fill(small, cv::RNG::UNIFORM, 40, 170);
    cv::resize(small, texture_, texture_.size(), 0, 0, cv::INTER_LINEAR);

    start_ = now();
    timer_ = create_wall_timer(std::chrono::duration<double>(1.0 / fps), [this] {tick();});
  }

private:
  struct Camera
  {
    Camera(rclcpp::Node * node, const std::string & side)
    : image(node->create_publisher<sensor_msgs::msg::Image>("/stereo/" + side + "/image_raw", 1)),
      info(node->create_publisher<sensor_msgs::msg::CameraInfo>("/stereo/" + side + "/camera_info", 1))
    {
    }
    rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr image;
    rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr info;
  };

  struct Box {double x, y, z, width, height; cv::Scalar color;};  // metres from the camera

  void draw(cv::Mat & picture, cv::Mat * disparity, const std::vector<Box> & boxes, double eye)
  {
    texture_.copyTo(picture);
    for (const auto & box : boxes) {
      const cv::Point corner(
        cvRound(kWidth / 2 + kFocal * (box.x - eye) / box.z),
        cvRound(kHeight / 2 + kFocal * box.y / box.z));
      const cv::Rect area(
        corner, cv::Size(cvRound(kFocal * box.width / box.z), cvRound(kFocal * box.height / box.z)));
      cv::rectangle(picture, area, box.color, cv::FILLED);
      cv::rectangle(picture, area, cv::Scalar(30, 30, 30), 3);
      if (disparity) {
        cv::rectangle(*disparity, area, cv::Scalar(kFocal * kBaseline / box.z), cv::FILLED);
      }
    }
  }

  void publish_camera(
    Camera & camera, const cv::Mat & picture, const rclcpp::Time & stamp, double shift)
  {
    std_msgs::msg::Header header;
    header.stamp = stamp;
    header.frame_id = "camera_left_optical";
    camera.image->publish(*cv_bridge::CvImage(header, "bgr8", picture).toImageMsg());
    sensor_msgs::msg::CameraInfo info;
    info.header = header;
    info.width = kWidth;
    info.height = kHeight;
    info.distortion_model = "plumb_bob";
    info.d.assign(5, 0.0);
    info.k = {kFocal, 0, kWidth / 2.0, 0, kFocal, kHeight / 2.0, 0, 0, 1};
    info.r = {1, 0, 0, 0, 1, 0, 0, 0, 1};
    info.p = {kFocal, 0, kWidth / 2.0, shift, 0, kFocal, kHeight / 2.0, 0, 0, 0, 1, 0};
    camera.info->publish(info);
  }

  void tick()
  {
    const auto stamp = now();
    const double t = (stamp - start_).seconds();

    const std::vector<Box> boxes = {
      {-1.6, -0.5, 3.2, 0.8, 1.4, {90, 140, 60}},
      {0.9 * std::sin(t * 0.5) - 0.2, -0.3, 1.8 + 0.8 * std::cos(t * 0.35), 0.5, 0.6, {170, 90, 230}},
      {0.35, 0.05, 0.9, 0.18, 0.25, {60, 150, 220}}};
    cv::Mat left, right;
    cv::Mat disparity(kHeight, kWidth, CV_32FC1, cv::Scalar(kFocal * kBaseline / 4.5));
    draw(left, &disparity, boxes, 0.0);
    draw(right, nullptr, boxes, kBaseline);
    disparity.colRange(0, 64).setTo(-1.0f);  // real matching finds nothing at the left edge
    // The two real cameras never fire at exactly the same moment.
    publish_camera(left_, left, stamp, 0.0);
    std_msgs::msg::Header header;
    header.stamp = stamp;
    header.frame_id = "camera_left_optical";
    straightened_->publish(*cv_bridge::CvImage(header, "bgr8", left).toImageMsg());
    publish_camera(
      right_, right, stamp + rclcpp::Duration::from_seconds(0.0004 + 0.0003 * std::sin(t * 9)),
      -kFocal * kBaseline);

    stereo_msgs::msg::DisparityImage depth;
    depth.header.stamp = stamp;
    depth.header.frame_id = "camera_left_optical";
    depth.image = *cv_bridge::CvImage(depth.header, "32FC1", disparity).toImageMsg();
    depth.f = kFocal;
    depth.t = kBaseline;
    depth.min_disparity = 0.0;
    depth.max_disparity = 64.0;
    disparity_->publish(depth);

    publish_position(stamp, t);
  }

  void publish_position(const rclcpp::Time & stamp, double t)
  {
    const double angle = t * 0.25;
    const double x = 3.2 * std::sin(angle), y = 2.0 * std::sin(2 * angle);
    const double yaw = std::atan2(4.0 * std::cos(2 * angle), 3.2 * std::cos(angle));

    nav_msgs::msg::Odometry odometry;
    odometry.header.stamp = stamp;
    odometry.header.frame_id = "odom";
    odometry.child_frame_id = "base_link";
    odometry.pose.pose.position.x = x;
    odometry.pose.pose.position.y = y;
    odometry.pose.pose.position.z = 1.2 + 0.2 * std::sin(t * 0.4);
    odometry.pose.pose.orientation.z = std::sin(yaw / 2);
    odometry.pose.pose.orientation.w = std::cos(yaw / 2);
    odometry.pose.covariance[0] = 0.01;

    std::vector<geometry_msgs::msg::TransformStamped> transforms(3);
    transforms[0].header = odometry.header;
    transforms[0].child_frame_id = "base_link";
    transforms[0].transform.translation.x = x;
    transforms[0].transform.translation.y = y;
    transforms[0].transform.translation.z = odometry.pose.pose.position.z;
    transforms[0].transform.rotation = odometry.pose.pose.orientation;
    transforms[1].header.stamp = stamp;
    transforms[1].header.frame_id = "map";
    transforms[1].child_frame_id = "odom";
    // A camera's own frame has x right, y down and z forward.
    transforms[2].header.stamp = stamp;
    transforms[2].header.frame_id = "base_link";
    transforms[2].child_frame_id = "camera_left_optical";
    transforms[2].transform.rotation.x = -0.5;
    transforms[2].transform.rotation.y = 0.5;
    transforms[2].transform.rotation.z = -0.5;
    transforms[2].transform.rotation.w = 0.5;
    broadcaster_.sendTransform(transforms);
    odometry_->publish(odometry);

    if (++ticks_ % 15 == 0) {
      reveal_map(x, y);
      nav_msgs::msg::OccupancyGrid grid;
      grid.header.stamp = stamp;
      grid.header.frame_id = "map";
      grid.info.resolution = kMapCell;
      grid.info.width = kMapSize;
      grid.info.height = kMapSize;
      grid.info.origin.position.x = grid.info.origin.position.y = -kMapSize * kMapCell / 2;
      grid.data = cells_;
      map_->publish(grid);
      publish_cloud(grid.header);
    }
  }

  // Uncovers a room, with its walls and two pillars, as the drone flies through it.
  void reveal_map(double x, double y)
  {
    for (int row = 0; row < kMapSize; ++row) {
      for (int column = 0; column < kMapSize; ++column) {
        const double cx = (column + 0.5) * kMapCell - 5.0, cy = (row + 0.5) * kMapCell - 5.0;
        if (std::hypot(cx - x, cy - y) > 2.2 || std::abs(cx) > 4.3 || std::abs(cy) > 3.2) {
          continue;
        }
        const bool wall = std::abs(cx) > 4.2 || std::abs(cy) > 3.1;
        const bool pillar = std::hypot(std::abs(cx) - 1.8, cy) < 0.25;
        cells_[row * kMapSize + column] = wall || pillar ? 100 : 0;
      }
    }
  }

  // The floor and 2.4 m high walls and pillars of the part uncovered so far.
  void publish_cloud(const std_msgs::msg::Header & header)
  {
    struct Dot {float x, y, z; uint8_t r, g, b;};
    std::vector<Dot> dots;
    for (int i = 0; i < kMapSize * kMapSize; ++i) {
      if (cells_[i] < 0) {
        continue;
      }
      const float x = (i % kMapSize + 0.5) * kMapCell - 5.0;
      const float y = (i / kMapSize + 0.5) * kMapCell - 5.0;
      if (cells_[i] == 0) {
        const bool light = (static_cast<int>(x + 10) + static_cast<int>(y + 10)) % 2;
        const uint8_t shade = light ? 150 : 105;
        dots.push_back({x, y, 0.0f, shade, shade, shade});
        continue;
      }
      const bool pillar = std::abs(x) < 3 && std::abs(y) < 1;
      for (float z = 0.0f; z < 2.4f; z += 0.08f) {
        const uint8_t shade = 90 + static_cast<int>(z * 45);
        dots.push_back(pillar ? Dot{x, y, z, 230, 90, 170} : Dot{x, y, z, shade, 140, 110});
      }
    }
    sensor_msgs::msg::PointCloud2 message;
    message.header = header;
    sensor_msgs::PointCloud2Modifier modifier(message);
    modifier.setPointCloud2FieldsByString(2, "xyz", "rgb");
    modifier.resize(dots.size());
    sensor_msgs::PointCloud2Iterator<float> place(message, "x");
    sensor_msgs::PointCloud2Iterator<uint8_t> color(message, "b");
    for (const auto & dot : dots) {
      place[0] = dot.x;
      place[1] = dot.y;
      place[2] = dot.z;
      color[0] = dot.b;
      color[1] = dot.g;
      color[2] = dot.r;
      ++place;
      ++color;
    }
    cloud_->publish(message);
  }

  tf2_ros::TransformBroadcaster broadcaster_;
  Camera left_;
  Camera right_;
  rclcpp::Publisher<stereo_msgs::msg::DisparityImage>::SharedPtr disparity_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odometry_;
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr map_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr straightened_;
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::Time start_;
  cv::Mat texture_;
  std::vector<int8_t> cells_;
  int ticks_ = 0;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<Demo>());
  rclcpp::shutdown();
  return 0;
}
