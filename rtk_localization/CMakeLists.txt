cmake_minimum_required(VERSION 3.8)
project(rtk_localization)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)

add_executable(rtk_localization_node
  src/rtk_localization_node.cpp
)
ament_target_dependencies(rtk_localization_node
  rclcpp
)

add_executable(rtk_sim_pose
  src/rtk_sim_pose.cpp
)
ament_target_dependencies(rtk_sim_pose
  rclcpp
  geometry_msgs
)

install(TARGETS
  rtk_localization_node
  rtk_sim_pose
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
