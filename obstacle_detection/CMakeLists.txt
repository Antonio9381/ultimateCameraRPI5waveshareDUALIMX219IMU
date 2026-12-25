cmake_minimum_required(VERSION 3.16)
project(drone_camera_obstacles)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
add_compile_options(-Wall -Wextra)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(stereo_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)

# A component, so it can later share a process with the depth node. Also built as obstacle_node.
add_library(obstacle_component SHARED src/obstacle_finder.cpp src/obstacle_node.cpp)
ament_target_dependencies(obstacle_component
  rclcpp rclcpp_components sensor_msgs stereo_msgs tf2 tf2_ros)
rclcpp_components_register_node(obstacle_component
  PLUGIN "ObstacleNode" EXECUTABLE obstacle_node)

install(TARGETS obstacle_component
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)

ament_package()
