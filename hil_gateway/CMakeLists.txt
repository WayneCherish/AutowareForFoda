cmake_minimum_required(VERSION 3.16)
project(hil_gateway VERSION 0.1.0)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(autoware_planning_msgs REQUIRED)
find_package(autoware_internal_planning_msgs REQUIRED)

include_directories(
  include
  ${CMAKE_CURRENT_SOURCE_DIR}/../hil_transport/include
)

add_executable(hil_gateway_node src/hil_gateway_node.cpp)
add_executable(hil_compare_hub tools/hil_compare_hub.cpp)
ament_target_dependencies(hil_gateway_node
  rclcpp
  nav_msgs
  geometry_msgs
  std_msgs
  autoware_planning_msgs
  autoware_internal_planning_msgs
)
# Link hil_transport from colcon build space
target_link_libraries(hil_gateway_node
  ${CMAKE_CURRENT_SOURCE_DIR}/../../../build/hil_transport/libhil_transport.a
)
target_link_libraries(hil_compare_hub
  ${CMAKE_CURRENT_SOURCE_DIR}/../../../build/hil_transport/libhil_transport.a
)

install(TARGETS hil_gateway_node
  hil_compare_hub
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
