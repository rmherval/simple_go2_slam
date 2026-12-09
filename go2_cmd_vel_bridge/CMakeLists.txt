cmake_minimum_required(VERSION 3.5)
project(go2_cmd_vel_bridge)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(unitree_api REQUIRED)

add_executable(cmd_vel_bridge src/cmd_vel_bridge.cpp)
ament_target_dependencies(cmd_vel_bridge
  geometry_msgs
  rclcpp
  unitree_api
)

install(TARGETS cmd_vel_bridge
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
