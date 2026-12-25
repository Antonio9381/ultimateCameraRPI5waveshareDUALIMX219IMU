#pragma once

#include <string>

#include <nlohmann/json.hpp>
#include <rclcpp/rclcpp.hpp>

// Reads and changes the params of a running ROS 2 node.
// Both throw std::runtime_error with a message for the person using the page.
nlohmann::ordered_json read_node_params(rclcpp::Node & self, const std::string & node_name);
void write_node_param(
  rclcpp::Node & self, const std::string & node_name, const std::string & param,
  const nlohmann::ordered_json & value);
