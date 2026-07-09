cmake_minimum_required(VERSION 3.8)
project(mobile_platform_sim_description)

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY config launch mesh urdf
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
