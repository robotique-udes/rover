cmake_minimum_required(VERSION 3.8)
project(rover_control)
 
find_package(ament_cmake REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(rover_msgs REQUIRED)

add_subdirectory(
  ${CMAKE_CURRENT_SOURCE_DIR}/../deps/rover_lib
  ${CMAKE_CURRENT_BINARY_DIR}/rover_lib_build
)
# Linked into a shared plugin
set_target_properties(rover_shared_libs PROPERTIES POSITION_INDEPENDENT_CODE ON)
 
add_library(rover_control SHARED src/rover_system.cpp)
target_compile_features(rover_control PUBLIC cxx_std_20)
target_include_directories(rover_control PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(rover_control
  hardware_interface pluginlib rclcpp rclcpp_lifecycle rover_msgs)
target_link_libraries(rover_control rover_shared_libs)
 
pluginlib_export_plugin_description_file(hardware_interface rover_control_plugins.xml)
 
install(TARGETS rover_control
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})
 
ament_package()