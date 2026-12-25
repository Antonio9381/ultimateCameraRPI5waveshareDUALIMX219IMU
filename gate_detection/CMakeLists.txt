cmake_minimum_required(VERSION 3.16)
project(drone_camera_gate_detection)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
add_compile_options(-Wall -Wextra)

find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgproc calib3d)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2 REQUIRED)

add_library(gate_detection SHARED src/detector.cpp src/gate_detection_node.cpp)
target_link_libraries(gate_detection ${OpenCV_LIBS})
ament_target_dependencies(gate_detection
  geometry_msgs rclcpp rclcpp_components sensor_msgs std_msgs tf2)
rclcpp_components_register_node(gate_detection
  PLUGIN "drone_camera_gate_detection::GateDetectionNode"
  EXECUTABLE gate_detection_node)

install(TARGETS gate_detection
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)

ament_package()
