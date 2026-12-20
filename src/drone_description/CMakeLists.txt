cmake_minimum_required(VERSION 3.16)
project(drone_description)

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY config launch meshes urdf worlds
  DESTINATION share/${PROJECT_NAME}
  PATTERN "meshes/meshes" EXCLUDE
)

install(
  PROGRAMS gcs_dashboard.py flight_dashboard.py
  DESTINATION share/${PROJECT_NAME}
)

install(
  FILES model.config
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
