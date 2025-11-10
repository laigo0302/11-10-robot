cmake_minimum_required(VERSION 3.8)
project(newarm_web_gui)

find_package(ament_cmake REQUIRED)

# Install static web assets
install(DIRECTORY web/
  DESTINATION share/${PROJECT_NAME}/web
)

ament_package()


