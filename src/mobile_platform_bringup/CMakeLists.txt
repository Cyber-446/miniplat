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
    scripts/drive_lateral_50cm.py
    scripts/drive_forward_simple.py
    scripts/odom_distance_monitor.py
    scripts/rotate_simple.py
    scripts/strafe_simple.py
    scripts/suggest_mecanum_odometry.py
    scripts/tf_odom_bridge.py
    scripts/turn_90deg.py
    scripts/wheel_command_debug.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
