cmake_minimum_required(VERSION 3.8)
project(robot_description)

find_package(ament_cmake REQUIRED)

# Install all robot model directories (each contains URDF + meshes)
install(
  DIRECTORY models/
  DESTINATION share/${PROJECT_NAME}/models
)

# Install shared resources
install(
  DIRECTORY images/
  DESTINATION share/${PROJECT_NAME}/images
)

install(
  DIRECTORY inspire_hand/
  DESTINATION share/${PROJECT_NAME}/inspire_hand
)

ament_package()
