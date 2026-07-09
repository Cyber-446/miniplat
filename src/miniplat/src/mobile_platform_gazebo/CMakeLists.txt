cmake_minimum_required(VERSION 3.8)
project(mobile_platform_gazebo)

# Находим зависимости ROS2 (обязательно для ament)
find_package(ament_cmake REQUIRED)
find_package(ros_gz REQUIRED)
find_package(robot_state_publisher REQUIRED)
find_package(ros2_control REQUIRED)
find_package(ros2_controllers REQUIRED)
find_package(mobile_platform_description REQUIRED)

# Установка директорий с launch-файлами, конфигами и мирами
install(DIRECTORY launch config worlds
        DESTINATION share/${PROJECT_NAME}
        USE_SOURCE_PERMISSIONS)

# Стандартная секция для пакетов без библиотек
if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
