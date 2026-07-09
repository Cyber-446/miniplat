cmake_minimum_required(VERSION 3.8)
project(mobile_platform_bringup)

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME}
)

install(
  PROGRAMS
    scripts/drive_forward_50cm.py
    scripts/odom_distance_monitor.py
    scripts/turn_90deg.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
