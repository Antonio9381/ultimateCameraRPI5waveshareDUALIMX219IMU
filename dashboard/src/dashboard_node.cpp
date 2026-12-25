// Serves the dashboard page and the small web API behind it.
//
// ROS callbacks run on the main thread. Each browser connection has its own thread, which
// waits for pictures, encodes them and sends them, so a slow browser never delays ROS.

#include <arpa/inet.h>
#include <httplib.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <deque>
#include <filesystem>
#include <fstream>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <nlohmann/json.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include "clouds.hpp"
#include "node_params.hpp"
#include "slam.hpp"
#include "system_stats.hpp"
#include "views.hpp"

using namespace std::chrono_literals;
using json = nlohmann::ordered_json;

namespace
{
json optional_json(const std::optional<double> & value)
{
  return value ? json(*value) : json(nullptr);
}

uint64_t number_param(const httplib::Request & request, const char * name)
{
  try {
    return std::stoull(request.get_param_value(name));
  } catch (const std::exception &) {
    return 0;
  }
}

// Accepts addresses that belong to a local network. A public website that points its own
// name at the drone would otherwise be able to read this page through the visitor's browser.
bool is_local_host(std::string host)
{
  if (host.empty()) {
    return false;
  }
  if (host.front() == '[') {
    return true;  // an IPv6 address
  }
  host = host.substr(0, host.find(':'));
  in_addr address;
  if (inet_pton(AF_INET, host.c_str(), &address) == 1 || host.find('.') == std::string::npos) {
    return true;
  }
  const auto ends_with = [&](const std::string & end) {
      return host.size() > end.size() && host.compare(host.size() - end.size(), end.size(), end) == 0;
    };
  return ends_with(".local") || ends_with(".lan") || ends_with(".home.arpa");
}

// How steadily one camera delivers. camera_info is tiny, so this is nearly free.
struct CameraWatch
{
  std::string side;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr subscription;
  RateMeter rate;
  std::deque<int64_t> stamps;  // nanoseconds
};
}  // namespace

class Dashboard : public rclcpp::Node
{
public:
  Dashboard()
  : Node("dashboard"), tf_(get_clock()), tf_listener_(tf_, this, false)
  {
    port_ = declare_parameter("port", 8080);
    address_ = declare_parameter("address", "0.0.0.0");
    allow_control_ = declare_parameter("allow_control", true);
    control_dir_ = declare_parameter("control_dir", "");
    depth_near_ = declare_parameter("depth_near", 0.4);
    depth_far_ = declare_parameter("depth_far", 5.0);
    const double max_fps = declare_parameter("max_fps", 10.0, any_number());
    const int quality = declare_parameter("jpeg_quality", 70);
    const double cloud_fps = declare_parameter("cloud_fps", 4.0, any_number());
    const int cloud_points = declare_parameter("cloud_points", 20000);
    if (max_fps <= 0.0 || cloud_fps <= 0.0 || cloud_points <= 0 || depth_near_ <= 0.0 || depth_far_ <= depth_near_) {
      throw std::invalid_argument(
              "max_fps, cloud_fps, cloud_points and depth_near must be above 0, "
              "and depth_far above depth_near");
    }

    views_ = std::make_unique<Views>(*this, max_fps, quality, depth_near_, depth_far_);
    const std::string map_frame = declare_parameter("map_frame", "map");
    const std::string stereo = declare_parameter("stereo_namespace", "/stereo");
    slam_ = std::make_unique<Slam>(
      *this, tf_, declare_parameter("odom_topic", "/rtabmap/odom"),
      declare_parameter("map_topic", "/rtabmap/map"), map_frame);
    // Stereo depth beyond twice the colour range is mostly noise, so it is left out in 3D.
    clouds_ = std::make_unique<Clouds>(
      *this, tf_, map_frame, cloud_fps, cloud_points, 2.0 * depth_far_, stereo);
    for (size_t i = 0; i < cameras_.size(); ++i) {
      cameras_[i].side = i == 0 ? "left" : "right";
      cameras_[i].subscription = create_subscription<sensor_msgs::msg::CameraInfo>(
        stereo + "/" + cameras_[i].side + "/camera_info", rclcpp::SensorDataQoS(),
        [this, i](sensor_msgs::msg::CameraInfo::ConstSharedPtr message) {
          on_camera_info(i, *message);
        });
    }

    sampler_timer_ = create_wall_timer(2s, [this] {sample_system();});
    cleanup_timer_ = create_wall_timer(1s, [this] {
          views_->drop_unused();
          clouds_->drop_unused();
          slam_->drop_unused();
        });
    sample_system();
    start_server();
  }

  ~Dashboard() override
  {
    server_.stop();
    if (server_thread_.joinable()) {
      server_thread_.join();
    }
  }

private:
  // Lets "max_fps:=10" work as well as "max_fps:=10.0".
  static rcl_interfaces::msg::ParameterDescriptor any_number()
  {
    rcl_interfaces::msg::ParameterDescriptor descriptor;
    descriptor.dynamic_typing = true;
    return descriptor;
  }

  double declare_parameter(
    const std::string & name, double default_value,
    const rcl_interfaces::msg::ParameterDescriptor & descriptor)
  {
    const auto value = Node::declare_parameter(name, rclcpp::ParameterValue(default_value), descriptor);
    return value.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER ?
           static_cast<double>(value.get<int64_t>()) : value.get<double>();
  }
  using Node::declare_parameter;

  void on_camera_info(size_t index, const sensor_msgs::msg::CameraInfo & info)
  {
    const int64_t stamp = rclcpp::Time(info.header.stamp).nanoseconds();
    std::lock_guard lock(camera_mutex_);
    if (index == 0) {
      left_center_ = {info.p[2], info.p[6]};
    }
    cameras_[index].rate.tick();
    auto & stamps = cameras_[index].stamps;
    stamps.push_back(stamp);
    if (stamps.size() > 60) {
      stamps.pop_front();
    }
  }

  json camera_state()
  {
    std::lock_guard lock(camera_mutex_);
    json result = {{"gap_ms", nullptr}, {"gap_worst_ms", nullptr}};
    for (const auto & camera : cameras_) {
      result[camera.side] = {
        {"fps", camera.rate.hz()}, {"age", optional_json(camera.rate.age())}};
    }
    if (cameras_[0].rate.hz() > 0.0 && cameras_[1].rate.hz() > 0.0) {
      // The gap from each left picture to the nearest right one. The newest left pictures are
      // skipped, because their partner may not have arrived yet.
      std::vector<double> gaps;
      const auto & left = cameras_[0].stamps;
      for (size_t i = 0; i + 2 < left.size(); ++i) {
        int64_t nearest = std::numeric_limits<int64_t>::max();
        for (const int64_t right : cameras_[1].stamps) {
          nearest = std::min(nearest, std::abs(right - left[i]));
        }
        gaps.push_back(nearest / 1e6);
      }
      if (gaps.size() >= 5) {
        std::sort(gaps.begin(), gaps.end());
        result["gap_ms"] = gaps[gaps.size() / 2];
        result["gap_worst_ms"] = gaps[gaps.size() * 95 / 100];
      }
    }
    return result;
  }

  // run.py describes itself in state.json. Null when the dashboard was started without it.
  json read_launcher()
  {
    if (control_dir_.empty()) {
      return nullptr;
    }
    std::ifstream file(std::filesystem::path(control_dir_) / "state.json");
    const auto state = json::parse(file, nullptr, false);
    return state.is_object() ? state : json(nullptr);
  }

  void sample_system()
  {
    std::vector<int> sessions;
    const auto launcher = read_launcher();
    if (launcher.is_object() && launcher.contains("commands") && launcher["commands"].is_object()) {
      for (const auto & command : launcher["commands"]) {
        if (command.is_object() && command.contains("pid") && command["pid"].is_number_integer()) {
          sessions.push_back(command["pid"]);
        }
      }
    }
    const auto stats = sampler_.sample(sessions);
    std::lock_guard lock(stats_mutex_);
    stats_ = stats;
  }

  json state()
  {
    json result;
    result["allow_control"] = allow_control_;
    result["depth_near"] = depth_near_;
    result["depth_far"] = depth_far_;
    result["cameras"] = camera_state();
    result["slam"] = slam_->state();
    result["launcher"] = read_launcher();
    {
      std::lock_guard lock(stats_mutex_);
      result["system"] = {
        {"cpu", stats_.cpu_percent}, {"memory_used_mb", stats_.memory_used_mb},
        {"memory_total_mb", stats_.memory_total_mb},
        {"temperature", optional_json(stats_.temperature_c)}};
      if (result["launcher"].is_object() && result["launcher"].contains("commands")) {
        for (auto & command : result["launcher"]["commands"]) {
          const auto cpu = command.is_object() && command.contains("pid") &&
            command["pid"].is_number_integer() ?
            stats_.session_cpu.find(command["pid"].get<int>()) : stats_.session_cpu.end();
          if (cpu != stats_.session_cpu.end()) {
            command["cpu"] = cpu->second;
          }
        }
      }
    }

    result["clouds"] = json::array();
    const auto rates = views_->rates();
    result["topics"] = json::array();
    for (const auto & [topic, types] : get_topic_names_and_types()) {
      const bool depth = std::count(types.begin(), types.end(), "stereo_msgs/msg/DisparityImage");
      const bool cloud = std::count(types.begin(), types.end(), "sensor_msgs/msg/PointCloud2");
      if ((depth || cloud) && count_publishers(topic) > 0) {
        result["clouds"].push_back(topic);
      }
      if ((!depth && !std::count(types.begin(), types.end(), "sensor_msgs/msg/Image")) ||
        count_publishers(topic) == 0)
      {
        continue;
      }
      const auto rate = rates.find(topic);
      result["topics"].push_back({
        {"name", topic}, {"depth", depth},
        {"fps", rate == rates.end() ? json(nullptr) : json(rate->second)}});
    }

    result["nodes"] = json::array();
    for (const auto & name : get_node_names()) {
      // ROS tools hide names that start with an underscore, and so does this page.
      if (name != get_fully_qualified_name() && name.find("/_") == std::string::npos) {
        result["nodes"].push_back(name);
      }
    }
    return result;
  }

  // Hands a change to run.py, which reports the result in state.json under the same id.
  json ask_launcher(const json & body)
  {
    if (!body.contains("set") || !body["set"].is_object()) {
      throw std::runtime_error("The request has no settings in it");
    }
    if (!read_launcher().is_object()) {
      throw std::runtime_error("Features can only be changed when run.py started the dashboard");
    }
    std::lock_guard lock(request_mutex_);
    const auto folder = std::filesystem::path(control_dir_);
    if (std::filesystem::exists(folder / "request.json")) {
      throw std::runtime_error("The launcher is still working on the last change");
    }
    const std::string id = std::to_string(now().nanoseconds());
    {
      std::ofstream file(folder / "request.json.part");
      file << json{{"id", id}, {"set", body["set"]}}.dump();
      if (!file.flush()) {
        throw std::runtime_error("The change could not be handed to the launcher");
      }
    }
    // Renaming makes the whole file appear at once, so run.py never reads half of it.
    std::filesystem::rename(folder / "request.json.part", folder / "request.json");
    return {{"id", id}};
  }

  static void send_json(httplib::Response & response, const json & body, int status = 200)
  {
    response.status = status;
    response.set_content(
      body.dump(-1, ' ', false, json::error_handler_t::replace), "application/json");
  }

  // Runs a request that changes something and turns failures into a message for the page.
  void change(
    const httplib::Request & request, httplib::Response & response,
    const std::function<json(const json &)> & action)
  {
    if (!allow_control_) {
      return send_json(response, {{"error", "This dashboard is view-only"}}, 403);
    }
    try {
      const auto body = json::parse(request.body);
      if (!body.is_object()) {
        throw std::runtime_error("The request could not be read");
      }
      send_json(response, action(body));
    } catch (const json::exception &) {
      send_json(response, {{"error", "The request could not be read"}}, 400);
    } catch (const std::exception & error) {
      send_json(response, {{"error", error.what()}}, 409);
    }
  }

  void start_server()
  {
    // Every open browser tab holds a few connections, and each one needs a thread.
    server_.new_task_queue = [] {return new httplib::ThreadPool(24);};
    server_.set_tcp_nodelay(true);
    server_.set_payload_max_length(64 * 1024);
    server_.set_default_headers({
        {"Cache-Control", "no-store"}, {"X-Content-Type-Options", "nosniff"},
        {"X-Frame-Options", "DENY"},
        {"Content-Security-Policy", "default-src 'self'; img-src 'self' blob:"}});

    server_.set_pre_routing_handler(
      [](const httplib::Request & request, httplib::Response & response) {
        // Another website cannot add this header without permission, so it cannot send changes.
        const bool own_page = request.method == "GET" || request.method == "HEAD" ||
          request.has_header("X-Drone-Dashboard");
        if (own_page && is_local_host(request.get_header_value("Host"))) {
          return httplib::Server::HandlerResponse::Unhandled;
        }
        send_json(response, {{"error", "Open the dashboard by the Pi's address or name"}}, 403);
        return httplib::Server::HandlerResponse::Handled;
      });

    server_.Get("/api/state", [this](const httplib::Request &, httplib::Response & response) {
        send_json(response, state());
      });

    server_.Get("/api/frame", [this](const httplib::Request & request, httplib::Response & response) {
        FrameRequest frame{request.get_param_value("topic"), number_param(request, "after"), {}};
        if (request.has_param("px") && request.has_param("py")) {
          const auto part = [&](const char * name) {
            const double value = std::strtod(request.get_param_value(name).c_str(), nullptr);
            return std::isfinite(value) ? std::clamp(value, 0.0, 1.0) : 0.0;
          };
          frame.probe = cv::Point2d(part("px"), part("py"));
        }
        const auto reply = views_->get(frame);
        switch (reply.status) {
          case FrameReply::Status::Ok:
            response.set_header("X-Seq", std::to_string(reply.seq));
            response.set_header("X-Fps", std::to_string(reply.fps));
            response.set_header("X-Depth", reply.is_depth ? "1" : "0");
            if (reply.distance) {
              response.set_header("X-Distance", std::to_string(*reply.distance));
            }
            response.set_content(reply.jpeg, "image/jpeg");
            break;
          case FrameReply::Status::NoNewFrame:
            response.status = 204;
            break;
          case FrameReply::Status::UnknownTopic:
            send_json(response, {{"error", reply.error}}, 404);
            break;
          case FrameReply::Status::TooManyViews:
            send_json(response, {{"error", reply.error}}, 429);
            break;
          case FrameReply::Status::Failed:
            response.set_header("X-Seq", std::to_string(reply.seq));
            send_json(response, {{"error", reply.error}}, 422);
            break;
        }
      });

    server_.Get("/api/cloud", [this](const httplib::Request & request, httplib::Response & response) {
        std::pair<double, double> center;
        {
          std::lock_guard lock(camera_mutex_);
          center = left_center_;
        }
        const auto reply =
          clouds_->get(request.get_param_value("topic"), number_param(request, "after"), center);
        switch (reply.status) {
          case CloudReply::Status::Ok:
            response.set_header("X-Seq", std::to_string(reply.seq));
            response.set_header("X-Scale", json(reply.scale).dump());
            response.set_header("X-On-Map", reply.on_map ? "1" : "0");
            response.set_content(reply.points, "application/octet-stream");
            break;
          case CloudReply::Status::NoNewCloud:
            response.status = 204;
            break;
          case CloudReply::Status::UnknownTopic:
            send_json(response, {{"error", reply.error}}, 404);
            break;
          case CloudReply::Status::Failed:
            send_json(response, {{"error", reply.error}}, 422);
            break;
        }
      });

    server_.Get("/api/path", [this](const httplib::Request & request, httplib::Response & response) {
        send_json(response, slam_->path(number_param(request, "epoch"), number_param(request, "after")));
      });

    server_.Get("/api/map", [this](const httplib::Request & request, httplib::Response & response) {
        const auto reply = slam_->map(number_param(request, "after"));
        if (!reply.ok) {
          response.status = 204;
          return;
        }
        response.set_header("X-Seq", std::to_string(reply.seq));
        response.set_header("X-Resolution", std::to_string(reply.resolution));
        response.set_header("X-Left", std::to_string(reply.left));
        response.set_header("X-Top", std::to_string(reply.top));
        response.set_content(reply.png, "image/png");
      });

    server_.Get("/api/params", [this](const httplib::Request & request, httplib::Response & response) {
        try {
          send_json(response, read_node_params(*this, request.get_param_value("node")));
        } catch (const std::exception & error) {
          send_json(response, {{"error", error.what()}}, 409);
        }
      });

    server_.Post("/api/params", [this](const httplib::Request & request, httplib::Response & response) {
        change(request, response, [this](const json & body) {
          const std::string node = body.at("node"), name = body.at("name");
          write_node_param(*this, node, name, body.at("value"));
          RCLCPP_INFO(
            get_logger(), "%s %s set to %s", node.c_str(), name.c_str(),
            body.at("value").dump().c_str());
          return json{{"ok", true}};
        });
      });

    server_.Post("/api/launcher", [this](const httplib::Request & request, httplib::Response & response) {
        change(request, response, [this](const json & body) {return ask_launcher(body);});
      });

    const auto web = ament_index_cpp::get_package_share_directory("drone_camera_dashboard") + "/web";
    if (!server_.set_mount_point("/", web)) {
      throw std::runtime_error("The dashboard's web files are missing: " + web);
    }
    if (!server_.bind_to_port(address_, port_)) {
      throw std::runtime_error(
              "Port " + std::to_string(port_) + " is in use. Set another one with the port param.");
    }
    server_thread_ = std::thread([this] {server_.listen_after_bind();});
    RCLCPP_INFO(get_logger(), "Dashboard is on http://<this computer's address>:%d", port_);
  }

  int port_ = 0;
  std::string address_;
  bool allow_control_ = true;
  std::string control_dir_;
  double depth_near_ = 0.0;
  double depth_far_ = 0.0;

  tf2_ros::Buffer tf_;
  tf2_ros::TransformListener tf_listener_;
  std::unique_ptr<Clouds> clouds_;
  std::unique_ptr<Views> views_;
  std::unique_ptr<Slam> slam_;

  std::mutex camera_mutex_;
  std::array<CameraWatch, 2> cameras_;
  std::pair<double, double> left_center_{0.0, 0.0};

  std::mutex stats_mutex_;
  SystemSampler sampler_;
  SystemStats stats_;

  std::mutex request_mutex_;
  rclcpp::TimerBase::SharedPtr sampler_timer_;
  rclcpp::TimerBase::SharedPtr cleanup_timer_;

  httplib::Server server_;
  std::thread server_thread_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  int result = 0;
  try {
    rclcpp::spin(std::make_shared<Dashboard>());
  } catch (const std::exception & error) {
    RCLCPP_FATAL(rclcpp::get_logger("dashboard"), "%s", error.what());
    result = 1;
  }
  rclcpp::shutdown();
  return result;
}
