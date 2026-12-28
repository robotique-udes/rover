cmake_minimum_required(VERSION 3.8)
project(rover_security)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 23)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(rover_msgs REQUIRED)

add_subdirectory(
  ${CMAKE_CURRENT_SOURCE_DIR}/../deps/rover_lib
  ${CMAKE_CURRENT_BINARY_DIR}/rover_lib_build
)

include_directories(include)

add_executable(heartbeat src/heartbeat.cpp)

ament_target_dependencies(heartbeat
                          rclcpp
                          rcl_interfaces
                          std_msgs)

add_executable(estop src/estop.cpp)
ament_target_dependencies(estop
                          rclcpp
                          rover_msgs)

add_executable(safety_gate src/safety_gate.cpp)
ament_target_dependencies(safety_gate
                          rclcpp
                          std_msgs
                          rover_msgs)
target_link_libraries(safety_gate rover_shared_libs)


install(DIRECTORY launch DESTINATION share/${PROJECT_NAME}/)
# install(DIRECTORY config DESTINATION share/${PROJECT_NAME})

install(TARGETS
          heartbeat
          estop
          safety_gate
        DESTINATION lib/${PROJECT_NAME})

ament_package()
