cmake_minimum_required(VERSION 3.8)
project(keyboard_speed_controller)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(autoware_control_msgs REQUIRED)
find_package(autoware_internal_planning_msgs REQUIRED)

# ---------------- 主节点 ----------------
add_executable(keyboard_speed_controller_node
  src/keyboard_speed_controller_node.cpp
)
ament_target_dependencies(keyboard_speed_controller_node
  rclcpp
  std_msgs
  nav_msgs
  builtin_interfaces
  autoware_control_msgs
  autoware_internal_planning_msgs
)
target_include_directories(keyboard_speed_controller_node PRIVATE src)

install(TARGETS keyboard_speed_controller_node
  DESTINATION lib/${PROJECT_NAME}
)

# ---------------- launch / 配置 ----------------
install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
