cmake_minimum_required(VERSION 3.16)
project(drone_camera_recognition)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
add_compile_options(-Wall -Wextra)

find_package(ament_cmake REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(onnxruntime_vendor REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgproc calib3d)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(stereo_msgs REQUIRED)
find_package(vision_msgs REQUIRED)

add_library(recognition_component SHARED src/recognition_node.cpp src/detector.cpp)
target_link_libraries(recognition_component onnxruntime::onnxruntime ${OpenCV_LIBS})
ament_target_dependencies(recognition_component
  ament_index_cpp cv_bridge rclcpp rclcpp_components sensor_msgs vision_msgs)
rclcpp_components_register_node(recognition_component
  PLUGIN "drone_camera::ImageRecognition" EXECUTABLE recognition_node)

add_library(tracking_component SHARED src/tracking_node.cpp src/tracker.cpp)
target_link_libraries(tracking_component ${OpenCV_LIBS})
ament_target_dependencies(tracking_component
  cv_bridge rclcpp rclcpp_components sensor_msgs stereo_msgs vision_msgs)
rclcpp_components_register_node(tracking_component
  PLUGIN "drone_camera::ObjectTracking" EXECUTABLE tracking_node)

install(TARGETS recognition_component tracking_component
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
install(FILES model/efficientdet_lite0_int8.onnx DESTINATION share/${PROJECT_NAME}/model)

ament_package()
