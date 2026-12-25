cmake_minimum_required(VERSION 3.16)
project(drone_camera_mapping)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
add_compile_options(-Wall -Wextra)

find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(RTABMap REQUIRED COMPONENTS core)
find_package(rtabmap_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_srvs REQUIRED)

add_library(mapping_component SHARED src/flight_map.cpp src/mapping_node.cpp)
target_link_libraries(mapping_component Eigen3::Eigen rtabmap::core)
ament_target_dependencies(mapping_component
  rclcpp rclcpp_components rtabmap_msgs sensor_msgs std_srvs)
rclcpp_components_register_node(mapping_component PLUGIN "MappingNode" EXECUTABLE mapping_node)

install(TARGETS mapping_component DESTINATION lib)

ament_package()
