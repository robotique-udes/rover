cmake_minimum_required(VERSION 3.8)
project(rover_description)

find_package(ament_cmake REQUIRED)

# The excluded files are only used to import the model from Onshape
install(DIRECTORY launch rviz urdf
  DESTINATION share/${PROJECT_NAME}
  PATTERN "config.json" EXCLUDE
  PATTERN "robot.pkl" EXCLUDE
  PATTERN "*.part" EXCLUDE)

ament_package()
