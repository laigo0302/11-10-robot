cmake_minimum_required(VERSION 3.5)
project(newarm_bringup)

find_package(ament_cmake REQUIRED)

install(DIRECTORY config launch rviz
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/arm_stack_starter.py
  scripts/auto_target_server.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()

