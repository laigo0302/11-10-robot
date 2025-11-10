cmake_minimum_required(VERSION 3.8)
project(newarm_hardware)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(controller_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(dynamixel_sdk REQUIRED)

include_directories(
  include
)

add_library(${PROJECT_NAME} SHARED
  src/newarm_system.cpp
  src/socketcan_client.cpp
  src/dxl_client.cpp
)

target_include_directories(${PROJECT_NAME} PRIVATE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

ament_target_dependencies(${PROJECT_NAME}
  rclcpp
  rclcpp_lifecycle
  hardware_interface
  pluginlib
  dynamixel_sdk
)

pluginlib_export_plugin_description_file(hardware_interface newarm_hardware_plugin.xml)

install(TARGETS ${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(DIRECTORY include/
  DESTINATION include
)

install(FILES newarm_hardware_plugin.xml
  DESTINATION share/${PROJECT_NAME}
)

# Homing utility executable
add_executable(newarm_home_joint1 src/home_joint1.cpp)
target_include_directories(newarm_home_joint1 PRIVATE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
)
target_link_libraries(newarm_home_joint1 ${PROJECT_NAME})
ament_target_dependencies(newarm_home_joint1 rclcpp)

install(TARGETS newarm_home_joint1
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

ament_package()

