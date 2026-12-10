cmake_minimum_required(VERSION 3.8)
project(rtk_map)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(yaml-cpp REQUIRED)

add_library(rtk_map_lib
  src/map_loader.cpp
  src/interpolation.cpp
)
target_include_directories(rtk_map_lib PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(rtk_map_lib yaml-cpp)
target_compile_features(rtk_map_lib PUBLIC cxx_std_17)

add_executable(rtk_map_node
  src/rtk_map_node.cpp
)
ament_target_dependencies(rtk_map_node
  rclcpp
)

add_executable(rtk_map_tool
  src/rtk_map_tool.cpp
)
target_link_libraries(rtk_map_tool rtk_map_lib)

install(TARGETS
  rtk_map_lib
  EXPORT rtk_map_lib_targets
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
install(TARGETS
  rtk_map_node
  rtk_map_tool
  DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY include/
  DESTINATION include
)

ament_export_targets(rtk_map_lib_targets HAS_LIBRARY_TARGET)
ament_export_include_directories(include)
ament_export_dependencies(yaml-cpp)
ament_package()
