cmake_minimum_required(VERSION 3.16)
project(drone_camera_gesture_recognition)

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
find_package(OpenCV REQUIRED COMPONENTS core imgproc)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(vision_msgs REQUIRED)

add_library(gesture_recognition_component SHARED src/gesture_node.cpp src/recognizer.cpp)
target_link_libraries(gesture_recognition_component onnxruntime::onnxruntime ${OpenCV_LIBS})
ament_target_dependencies(gesture_recognition_component
  ament_index_cpp cv_bridge rclcpp rclcpp_components sensor_msgs std_msgs vision_msgs)
rclcpp_components_register_node(gesture_recognition_component
  PLUGIN "drone_camera::GestureRecognition" EXECUTABLE gesture_recognition_node)

install(TARGETS gesture_recognition_component
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
install(DIRECTORY models DESTINATION share/${PROJECT_NAME})

ament_package()
