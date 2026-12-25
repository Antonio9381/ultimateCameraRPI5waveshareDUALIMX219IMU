cmake_minimum_required(VERSION 3.16)
project(drone_camera_qr_codes)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
add_compile_options(-Wall -Wextra)

find_package(ament_cmake REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgproc calib3d)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(vision_msgs REQUIRED)
find_package(ZXing REQUIRED)

add_library(qr_codes_component SHARED src/qr_codes_node.cpp src/reader.cpp)
target_link_libraries(qr_codes_component ZXing::ZXing ${OpenCV_LIBS})
ament_target_dependencies(qr_codes_component
  cv_bridge rclcpp rclcpp_components sensor_msgs vision_msgs)
rclcpp_components_register_node(qr_codes_component
  PLUGIN "drone_camera::QrCodes" EXECUTABLE qr_codes_node)

install(TARGETS qr_codes_component
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)

ament_package()
