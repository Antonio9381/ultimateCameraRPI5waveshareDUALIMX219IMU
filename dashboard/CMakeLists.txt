cmake_minimum_required(VERSION 3.16)
project(drone_camera_dashboard)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
add_compile_options(-Wall -Wextra)

find_package(ament_cmake REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(nlohmann_json REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgproc imgcodecs)
find_package(PkgConfig REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(stereo_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(Threads REQUIRED)
pkg_check_modules(HTTPLIB REQUIRED IMPORTED_TARGET cpp-httplib)

add_executable(dashboard_node
  src/clouds.cpp
  src/dashboard_node.cpp
  src/node_params.cpp
  src/slam.cpp
  src/system_stats.cpp
  src/views.cpp)
target_link_libraries(dashboard_node
  PkgConfig::HTTPLIB nlohmann_json::nlohmann_json Threads::Threads ${OpenCV_LIBS})
ament_target_dependencies(dashboard_node
  ament_index_cpp cv_bridge nav_msgs rclcpp sensor_msgs stereo_msgs tf2_ros)

# Made-up camera, depth and SLAM data, for trying the page without a drone.
add_executable(demo_node src/demo_node.cpp)
target_link_libraries(demo_node ${OpenCV_LIBS})
ament_target_dependencies(demo_node
  cv_bridge nav_msgs rclcpp sensor_msgs stereo_msgs tf2_ros)

install(TARGETS dashboard_node demo_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY web DESTINATION share/${PROJECT_NAME})

ament_package()
