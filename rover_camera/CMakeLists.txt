cmake_minimum_required(VERSION 3.8)
project(rover_camera)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 23)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(OpenCV REQUIRED)
find_package(rover_msgs REQUIRED)
find_package(rcl_interfaces REQUIRED)

include_directories( ${OpenCV_INCLUDE_DIRS} )
add_subdirectory(
  ${CMAKE_CURRENT_SOURCE_DIR}/../deps/rover_lib
  ${CMAKE_CURRENT_BINARY_DIR}/rover_lib_build
)

add_executable(media_server src/camera_node.cpp
                src/video_recording.cpp)
ament_target_dependencies(media_server
                          rclcpp
                          rover_msgs
                          OpenCV)
target_link_libraries(media_server 
                        ${OpenCV_LIBS}
                        rover_shared_libs)

include_directories(${OpenCV_INCLUDE_DIRS})

add_executable(aruco_detection
  src/aruco_detection/aruco_detection_node.cpp
  src/aruco_detection/detection.cpp
  src/aruco_detection/process_frame.cpp
  src/aruco_detection/image_capture.cpp
)
ament_target_dependencies(aruco_detection rclcpp rover_msgs rcl_interfaces)
target_link_libraries(aruco_detection ${OpenCV_LIBS} rover_shared_libs)

add_executable(panorama
  src/panorama_manager.cpp
  src/panorama_processor.cpp
)
ament_target_dependencies(panorama rclcpp rover_msgs rcl_interfaces)
target_link_libraries(panorama ${OpenCV_LIBS} rover_shared_libs)

install(DIRECTORY launch DESTINATION share/${PROJECT_NAME}/)

install(TARGETS
  media_server
  aruco_detection
  panorama
  DESTINATION lib/${PROJECT_NAME}/
)

if(BUILD_TESTING)
  find_package(ament_cmake_ros REQUIRED)
  find_package(PkgConfig REQUIRED)
  pkg_check_modules(GST REQUIRED IMPORTED_TARGET gstreamer-rtsp-server-1.0 gstreamer-app-1.0)

  # Same nodes as above, only the parts of rover_lib that depend on the real cameras are replaced
  add_executable(aruco_detection_test_node
    src/aruco_detection/aruco_detection_node.cpp
    src/aruco_detection/detection.cpp
    src/aruco_detection/process_frame.cpp
    src/aruco_detection/image_capture.cpp
    test/stubs/ip_pinging.cpp
  )
  ament_target_dependencies(aruco_detection_test_node rclcpp rover_msgs rcl_interfaces)
  target_link_libraries(aruco_detection_test_node ${OpenCV_LIBS} rover_shared_libs)

  add_executable(panorama_test_node
    src/panorama_manager.cpp
    src/panorama_processor.cpp
    test/stubs/camera_ids.cpp
  )
  ament_target_dependencies(panorama_test_node rclcpp rover_msgs rcl_interfaces)
  target_link_libraries(panorama_test_node ${OpenCV_LIBS} rover_shared_libs)

  # Each test runs with its own ROS_DOMAIN_ID and only on this computer, it can't send commands to a real rover
  function(add_camera_test name_ node_)
    ament_add_ros_isolated_gtest(${name_}
      test/${name_}.cpp
      test/node_process.cpp
      test/rtsp_test_server.cpp
      TIMEOUT 180
      ENV ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
    )
    ament_target_dependencies(${name_} rclcpp rover_msgs)
    target_link_libraries(${name_} ${OpenCV_LIBS} PkgConfig::GST)
    string(TOUPPER ${node_} node_definition)
    string(REGEX REPLACE "_TEST_NODE$" "" node_definition ${node_definition})
    target_compile_definitions(${name_} PRIVATE ${node_definition}_EXECUTABLE="$<TARGET_FILE:${node_}>")
    add_dependencies(${name_} ${node_})
  endfunction()

  add_camera_test(test_media_server media_server)
  add_camera_test(test_aruco_detection aruco_detection_test_node)
  add_camera_test(test_panorama panorama_test_node)
endif()

ament_package()