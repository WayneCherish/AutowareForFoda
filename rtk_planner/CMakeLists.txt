cmake_minimum_required(VERSION 3.8)
project(rtk_planner)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rtk_map REQUIRED)
find_package(autoware_internal_planning_msgs REQUIRED)
find_package(autoware_planning_msgs REQUIRED)
find_package(autoware_vehicle_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(hil_core REQUIRED)

add_executable(rtk_waypoint_follower
  src/rtk_waypoint_follower.cpp
)
ament_target_dependencies(rtk_waypoint_follower
  rclcpp
  rtk_map
  autoware_internal_planning_msgs
  autoware_planning_msgs
  autoware_vehicle_msgs
  nav_msgs
  std_msgs
  std_srvs
  visualization_msgs
)
target_link_libraries(rtk_waypoint_follower hil_core::hil_core)

install(TARGETS rtk_waypoint_follower
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
