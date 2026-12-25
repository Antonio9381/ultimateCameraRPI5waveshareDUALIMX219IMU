cmake_minimum_required(VERSION 3.16)
project(drone_camera_face_recognition)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
add_compile_options(-Wall -Wextra)

find_package(ament_cmake REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgproc imgcodecs objdetect)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(vision_msgs REQUIRED)

# The two models come from OpenCV Zoo while building, because the second is 37 MB. They are fixed
# to one version and checked. Licences: YuNet is MIT, SFace is Apache 2.0.
# This YuNet is the last one that works with the OpenCV 4.6 in Ubuntu 24.04. Later ones need 4.8.
set(models_url https://media.githubusercontent.com/media/opencv/opencv_zoo/088c3571ec70df15100a5e4c26894d95951e92e9/models)
function(download_model path hash)
  get_filename_component(name ${path} NAME)
  set(file ${CMAKE_CURRENT_BINARY_DIR}/models/${name})
  # The server is sometimes busy for a moment, so try a few times.
  foreach(wait 0 2 5 15 30)
    if(EXISTS ${file})
      file(SHA256 ${file} found)
      if(found STREQUAL hash)
        return()
      endif()
    endif()
    execute_process(COMMAND ${CMAKE_COMMAND} -E sleep ${wait})
    message(STATUS "Downloading ${name}")
    file(DOWNLOAD ${models_url}/${path} ${file} STATUS result TLS_VERIFY ON INACTIVITY_TIMEOUT 60)
    message(STATUS "Result: ${result}")
  endforeach()
  file(SHA256 ${file} found)
  if(NOT found STREQUAL hash)
    message(FATAL_ERROR "${name} could not be downloaded. Check the internet connection and build again")
  endif()
endfunction()
download_model(face_detection_yunet/face_detection_yunet_2022mar.onnx
  50ef07f702a31741ca46a4c0d947773b64143b9362780237bf0d427d6c79bab7)
download_model(face_recognition_sface/face_recognition_sface_2021dec.onnx
  0ba9fbfa01b5270c96627c4ef784da859931e02f04419c829e83484087c34e79)

add_library(face_recognition_component SHARED
  src/face_recognition_node.cpp src/face_models.cpp src/known_people.cpp src/face_tracks.cpp)
target_link_libraries(face_recognition_component ${OpenCV_LIBS})
ament_target_dependencies(face_recognition_component
  ament_index_cpp cv_bridge rclcpp rclcpp_components sensor_msgs vision_msgs)
rclcpp_components_register_node(face_recognition_component
  PLUGIN "drone_camera::FaceRecognition" EXECUTABLE face_recognition_node)

add_executable(enroll src/enroll.cpp src/face_models.cpp)
target_link_libraries(enroll ${OpenCV_LIBS})
ament_target_dependencies(enroll ament_index_cpp cv_bridge rclcpp sensor_msgs)

install(TARGETS face_recognition_component
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
install(TARGETS enroll DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY ${CMAKE_CURRENT_BINARY_DIR}/models DESTINATION share/${PROJECT_NAME})

ament_package()
