cmake_minimum_required(VERSION 3.8)
project(newarm_teleop_gui)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(rclpy REQUIRED)
find_package(trajectory_msgs REQUIRED)

ament_python_install_package(${PROJECT_NAME})

install(
  PROGRAMS
    newarm_teleop_gui/trajectory_gui.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()