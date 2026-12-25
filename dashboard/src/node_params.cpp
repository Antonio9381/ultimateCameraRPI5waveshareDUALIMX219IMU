#include "node_params.hpp"

#include <algorithm>
#include <chrono>
#include <memory>
#include <stdexcept>
#include <vector>

using namespace std::chrono_literals;
using json = nlohmann::ordered_json;

namespace
{
constexpr auto kTimeout = 2s;

std::shared_ptr<rclcpp::AsyncParametersClient> connect(
  rclcpp::Node & self, const std::string & node_name)
{
  const auto names = self.get_node_names();
  if (std::find(names.begin(), names.end(), node_name) == names.end()) {
    throw std::runtime_error(node_name + " is not running");
  }
  auto client = std::make_shared<rclcpp::AsyncParametersClient>(&self, node_name);
  if (!client->wait_for_service(kTimeout)) {
    throw std::runtime_error(node_name + " did not answer");
  }
  return client;
}

template<typename Future>
auto wait(Future future, const std::string & node_name)
{
  if (future.wait_for(kTimeout) != std::future_status::ready) {
    throw std::runtime_error(node_name + " did not answer");
  }
  return future.get();
}

json to_json(const rclcpp::Parameter & param)
{
  switch (param.get_type()) {
    case rclcpp::ParameterType::PARAMETER_BOOL: return param.as_bool();
    case rclcpp::ParameterType::PARAMETER_INTEGER: return param.as_int();
    case rclcpp::ParameterType::PARAMETER_DOUBLE: return param.as_double();
    case rclcpp::ParameterType::PARAMETER_STRING: return param.as_string();
    default: return param.value_to_string();  // lists are shown but cannot be edited
  }
}
}  // namespace

json read_node_params(rclcpp::Node & self, const std::string & node_name)
{
  const auto client = connect(self, node_name);
  auto names = wait(client->list_parameters({}, 0), node_name).names;
  std::sort(names.begin(), names.end());
  if (names.empty()) {
    return json::array();
  }
  // Both requests are sent before waiting for either.
  auto values_future = client->get_parameters(names);
  auto descriptions_future = client->describe_parameters(names);
  const auto values = wait(values_future, node_name);
  const auto descriptions = wait(descriptions_future, node_name);

  auto result = json::array();
  for (size_t i = 0; i < values.size() && i < descriptions.size(); ++i) {
    const auto & description = descriptions[i];
    if (values[i].get_name().rfind("qos_overrides.", 0) == 0) {
      continue;  // fixed when the node starts, so they would only clutter the page
    }
    json entry = {
      {"name", values[i].get_name()}, {"type", values[i].get_type_name()},
      {"value", to_json(values[i])}, {"description", description.description},
      {"read_only", description.read_only}};
    if (!description.integer_range.empty()) {
      const auto & range = description.integer_range.front();
      entry["min"] = range.from_value;
      entry["max"] = range.to_value;
      entry["step"] = range.step;
    } else if (!description.floating_point_range.empty()) {
      const auto & range = description.floating_point_range.front();
      entry["min"] = range.from_value;
      entry["max"] = range.to_value;
      entry["step"] = range.step;
    }
    result.push_back(entry);
  }
  return result;
}

void write_node_param(
  rclcpp::Node & self, const std::string & node_name, const std::string & param,
  const json & value)
{
  const auto client = connect(self, node_name);
  const auto current = wait(client->get_parameters({param}), node_name);
  if (current.empty() || current.front().get_type() == rclcpp::ParameterType::PARAMETER_NOT_SET) {
    throw std::runtime_error(node_name + " has no param called " + param);
  }

  // Keep the type the node declared: 1 for a decimal param has to be sent as 1.0.
  rclcpp::Parameter changed;
  const auto type = current.front().get_type();
  if (type == rclcpp::ParameterType::PARAMETER_BOOL && value.is_boolean()) {
    changed = rclcpp::Parameter(param, value.get<bool>());
  } else if (type == rclcpp::ParameterType::PARAMETER_INTEGER && value.is_number_integer()) {
    changed = rclcpp::Parameter(param, value.get<int64_t>());
  } else if (type == rclcpp::ParameterType::PARAMETER_DOUBLE && value.is_number()) {
    changed = rclcpp::Parameter(param, value.get<double>());
  } else if (type == rclcpp::ParameterType::PARAMETER_STRING && value.is_string()) {
    changed = rclcpp::Parameter(param, value.get<std::string>());
  } else {
    throw std::runtime_error(param + " needs a value of type " + current.front().get_type_name());
  }

  const auto results = wait(client->set_parameters({changed}), node_name);
  if (results.empty() || !results.front().successful) {
    const std::string reason = results.empty() ? "" : results.front().reason;
    throw std::runtime_error(
            node_name + " refused the change" + (reason.empty() ? "" : ": " + reason));
  }
}
