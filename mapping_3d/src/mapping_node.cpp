// Collects the 3D points behind every place on SLAM's map, and publishes and saves them as one map.
#include <algorithm>
#include <chrono>
#include <cstring>
#include <ctime>
#include <filesystem>
#include <map>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <rtabmap/core/Compression.h>
#include <rtabmap/core/LaserScan.h>
#include <rtabmap_msgs/msg/map_graph.hpp>
#include <rtabmap_msgs/srv/get_map.hpp>
#include <rtabmap_msgs/srv/get_node_data.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <std_srvs/srv/trigger.hpp>

#include "flight_map.hpp"

using namespace std::chrono_literals;
using rtabmap_msgs::msg::MapGraph;
using rtabmap_msgs::srv::GetMap;
using rtabmap_msgs::srv::GetNodeData;
using sensor_msgs::msg::PointCloud2;
using std_srvs::srv::Trigger;
using Clock = std::chrono::steady_clock;

namespace
{
constexpr size_t kPlacesPerRequest = 10;
constexpr auto kReplyTimeout = 10s;

double seconds_since(Clock::time_point start)
{
  return std::chrono::duration<double>(Clock::now() - start).count();
}
}  // namespace

class MappingNode : public rclcpp::Node
{
public:
  explicit MappingNode(const rclcpp::NodeOptions & options)
  : Node("mapping_3d", options),
    voxel_size_(static_cast<float>(setting("voxel_size", 0.05, 0.01, 10.0))),
    max_points_(static_cast<size_t>(setting("max_points", 2000000, 1000, 100000000))),
    map_(voxel_size_, max_points_),
    publish_every_(setting("publish_every", 2.0, 0.1, 3600.0)),
    save_every_(setting("save_every", 60.0, 0.0, 86400.0)),
    save_folder_(fixed("save_folder", std::string("maps")))
  {
    const std::string slam = fixed("slam_namespace", std::string("/rtabmap"));
    const auto latched = rclcpp::QoS(1).transient_local();
    cloud_ = create_publisher<PointCloud2>("~/cloud", latched);
    full_map_ = create_client<GetMap>(slam + "/rtabmap/get_map_data");
    place_data_ = create_client<GetNodeData>(slam + "/rtabmap/get_node_data");
    graph_ = create_subscription<MapGraph>(
      slam + "/mapGraph", latched, [this](MapGraph::ConstSharedPtr message) {on_graph(*message);});
    save_ = create_service<Trigger>(
      "~/save", [this](Trigger::Request::ConstSharedPtr, Trigger::Response::SharedPtr reply) {
        reply->success = save(reply->message);
      });
    timer_ = create_wall_timer(200ms, [this] {tick();});
  }

  ~MappingNode() override
  {
    if (save_every_ > 0.0 && unsaved_) {
      save_and_log();
    }
  }

private:
  template<typename T>
  T fixed(const std::string & name, T value)
  {
    rcl_interfaces::msg::ParameterDescriptor descriptor;
    descriptor.read_only = true;
    return declare_parameter(name, value, descriptor);
  }

  template<typename T>
  T setting(const std::string & name, T value, T lowest, T highest)
  {
    const auto result = static_cast<T>(fixed(name, value));
    if (!(result >= lowest && result <= highest)) {
      throw std::invalid_argument(
              name + " must be from " + std::to_string(lowest) + " to " + std::to_string(highest));
    }
    return result;
  }

  void on_graph(const MapGraph & message)
  {
    frame_ = message.header.frame_id;
    poses_ = read_poses(message);
    // The newest place can still disappear, for example while the drone hovers or only looks up
    // its position in a saved map. So it is fetched once a newer one has followed it.
    for (const auto & [id, pose] : poses_) {
      if (!map_.has(id) && id != poses_.rbegin()->first) {
        wanted_.insert_or_assign(id, pose);
      }
    }
    apply_poses();
  }

  void apply_poses()
  {
    const int group = map_.group();
    const float voxel_size = map_.voxel_size();
    if (map_.update_poses(poses_)) {
      unpublished_ = unsaved_ = true;
    }
    if (map_.group() != group) {
      file_.clear();  // an unconnected map gets its own file
    }
    if (map_.voxel_size() != voxel_size) {
      RCLCPP_WARN(
        get_logger(), "The map reached max_points, so its detail is now %.0f cm",
        map_.voxel_size() * 100.0);
    }
  }

  void tick()
  {
    if (asked_full_map_ && !place_data_->service_is_ready()) {
      start_over();
    }
    if (waiting_since_ && Clock::now() - *waiting_since_ > kReplyTimeout) {
      stop_waiting();
    }
    if (!waiting_since_) {
      ask();
    }
    // A large map takes longer to put together, so it is published less often.
    if (unpublished_ && cloud_->get_subscription_count() > 0 &&
      seconds_since(published_) > std::max(publish_every_, 10.0 * publish_took_))
    {
      publish();
    }
    if (save_every_ > 0.0 && unsaved_ && seconds_since(saved_) > save_every_) {
      save_and_log();
    }
  }

  // SLAM stopped. If it comes back, it may be with another map that reuses the same numbers.
  void start_over()
  {
    RCLCPP_WARN(get_logger(), "SLAM stopped, so the map starts again when it is back");
    if (save_every_ > 0.0 && unsaved_) {
      save_and_log();
    }
    stop_waiting();
    map_ = FlightMap(voxel_size_, max_points_);
    poses_.clear();
    wanted_.clear();
    file_.clear();
    asked_full_map_ = unpublished_ = unsaved_ = false;
  }

  void stop_waiting()
  {
    full_map_->prune_pending_requests();
    place_data_->prune_pending_requests();
    waiting_since_.reset();
  }

  // Asks SLAM for one thing at a time, so that this never holds up its real work for long.
  void ask()
  {
    if (!asked_full_map_) {
      // Places that SLAM has dropped from its memory are only in this reply. There are some if
      // SLAM was already running, or if it continues a saved map.
      if (!full_map_->service_is_ready() || !place_data_->service_is_ready()) {
        return;
      }
      auto request = std::make_shared<GetMap::Request>();
      request->global_map = true;
      request->optimized = true;
      request->graph_only = true;
      full_map_->async_send_request(request, [this](rclcpp::Client<GetMap>::SharedFuture reply) {
          waiting_since_.reset();
          asked_full_map_ = true;
          frame_ = reply.get()->data.header.frame_id;
          const auto poses = read_poses(reply.get()->data.graph);
          wanted_.insert(poses.begin(), poses.end());
          if (poses_.empty()) {
            poses_ = poses;
          }
        });
    } else if (!wanted_.empty()) {
      auto request = std::make_shared<GetNodeData::Request>();
      request->grid = true;
      for (const auto & [id, pose] : wanted_) {
        request->ids.push_back(id);
        if (request->ids.size() == kPlacesPerRequest) {
          break;
        }
      }
      place_data_->async_send_request(
        request, [this, ids = request->ids](rclcpp::Client<GetNodeData>::SharedFuture reply) {
          waiting_since_.reset();
          on_places(ids, *reply.get());
        });
    } else {
      return;
    }
    waiting_since_ = Clock::now();
  }

  void on_places(const std::vector<int> & ids, const GetNodeData::Response & reply)
  {
    for (const auto & place : reply.data) {
      const auto wanted = wanted_.find(place.id);
      if (wanted == wanted_.end()) {
        continue;
      }
      std::vector<MapPoint> points;
      read_points(place.data.grid_ground, points);
      read_points(place.data.grid_obstacles, points);
      map_.add(place.id, place.map_id, wanted->second, points);
      unpublished_ = unsaved_ = true;
    }
    for (const int id : ids) {
      wanted_.erase(id);  // including any that SLAM no longer has
    }
    apply_poses();
  }

  static std::map<int, Eigen::Isometry3f> read_poses(const MapGraph & message)
  {
    std::map<int, Eigen::Isometry3f> poses;
    for (size_t i = 0; i < std::min(message.poses_id.size(), message.poses.size()); ++i) {
      if (message.poses_id[i] <= 0) {
        continue;  // a landmark, not a place
      }
      const auto & p = message.poses[i].position;
      const auto & q = message.poses[i].orientation;
      Eigen::Isometry3f pose = Eigen::Isometry3f::Identity();
      pose.translate(Eigen::Vector3d(p.x, p.y, p.z).cast<float>());
      pose.rotate(Eigen::Quaterniond(q.w, q.x, q.y, q.z).normalized().cast<float>());
      poses.emplace(message.poses_id[i], pose);
    }
    return poses;
  }

  static void read_points(const std::vector<uint8_t> & bytes, std::vector<MapPoint> & points)
  {
    if (bytes.empty()) {
      return;
    }
    const auto scan = rtabmap::LaserScan::backwardCompatibility(rtabmap::uncompressData(bytes));
    if (scan.isEmpty() || scan.is2d()) {
      return;
    }
    for (int i = 0; i < scan.size(); ++i) {
      const float * from = scan.data().ptr<float>(0, i);
      MapPoint point{from[0], from[1], from[2], 160, 160, 160};
      if (scan.hasRGB()) {
        uint32_t color;
        std::memcpy(&color, from + scan.getRGBOffset(), sizeof(color));
        point.r = color >> 16 & 255;
        point.g = color >> 8 & 255;
        point.b = color & 255;
      }
      points.push_back(point);
    }
  }

  void publish()
  {
    const auto start = Clock::now();
    const auto points = map_.points();
    auto message = std::make_unique<PointCloud2>();
    message->header.stamp = now();
    message->header.frame_id = frame_;
    sensor_msgs::PointCloud2Modifier layout(*message);
    layout.setPointCloud2Fields(
      4, "x", 1, sensor_msgs::msg::PointField::FLOAT32, "y", 1, sensor_msgs::msg::PointField::FLOAT32,
      "z", 1, sensor_msgs::msg::PointField::FLOAT32, "rgb", 1, sensor_msgs::msg::PointField::FLOAT32);
    layout.resize(points.size());
    uint8_t * to = message->data.data();
    for (const auto & point : points) {
      const uint32_t color = point.r << 16 | point.g << 8 | point.b;
      std::memcpy(to, &point.x, 12);
      std::memcpy(to + 12, &color, 4);
      to += message->point_step;
    }
    cloud_->publish(std::move(message));
    published_ = Clock::now();
    publish_took_ = seconds_since(start);
    unpublished_ = false;
  }

  // Fills in what to tell the person who asked. Returns true if the map was saved.
  bool save(std::string & message)
  {
    saved_ = Clock::now();
    const auto points = map_.points();
    if (points.empty()) {
      message = "There is no map to save yet";
      return false;
    }
    try {
      if (file_.empty()) {
        file_ = new_file();
      }
      write_ply(file_, points);
    } catch (const std::exception & error) {
      message = std::string("The map was not saved: ") + error.what();
      return false;
    }
    unsaved_ = false;
    message = "Saved " + std::to_string(points.size()) + " points to " + file_;
    return true;
  }

  void save_and_log()
  {
    std::string message;
    if (save(message)) {
      RCLCPP_INFO(get_logger(), "%s", message.c_str());
    } else {
      RCLCPP_ERROR(get_logger(), "%s", message.c_str());
    }
  }

  // Named after the time, so that no flight overwrites another.
  std::string new_file() const
  {
    std::filesystem::create_directories(save_folder_);
    const std::time_t time = std::time(nullptr);
    char name[32];
    std::strftime(name, sizeof(name), "%Y-%m-%d_%H-%M-%S", std::gmtime(&time));
    const auto base = std::filesystem::path(save_folder_) / name;
    std::string path = base.string() + ".ply";
    for (int i = 2; std::filesystem::exists(path); ++i) {
      path = base.string() + "_" + std::to_string(i) + ".ply";
    }
    return path;
  }

  const float voxel_size_;
  const size_t max_points_;
  FlightMap map_;
  const double publish_every_;
  const double save_every_;
  const std::string save_folder_;

  std::string frame_ = "map";
  std::map<int, Eigen::Isometry3f> poses_;   // SLAM's newest positions
  std::map<int, Eigen::Isometry3f> wanted_;  // places whose points are still to be fetched
  bool asked_full_map_ = false;
  std::optional<Clock::time_point> waiting_since_;

  bool unpublished_ = false;
  bool unsaved_ = false;
  std::string file_;
  double publish_took_ = 0.0;
  Clock::time_point published_;
  Clock::time_point saved_ = Clock::now();

  rclcpp::Publisher<PointCloud2>::SharedPtr cloud_;
  rclcpp::Client<GetMap>::SharedPtr full_map_;
  rclcpp::Client<GetNodeData>::SharedPtr place_data_;
  rclcpp::Subscription<MapGraph>::SharedPtr graph_;
  rclcpp::Service<Trigger>::SharedPtr save_;
  rclcpp::TimerBase::SharedPtr timer_;
};

RCLCPP_COMPONENTS_REGISTER_NODE(MappingNode)
