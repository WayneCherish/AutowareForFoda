cmake_minimum_required(VERSION 3.16)
project(hil_core VERSION 0.1.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

add_library(hil_core STATIC
  src/vehicle_model.cpp
  src/trajectory_store.cpp
  src/planner.cpp
  src/controller.cpp
  src/speed_controller.cpp
  src/consistency.cpp
)
target_include_directories(hil_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_compile_options(hil_core PRIVATE -Wall -Wextra)

# Install
install(TARGETS hil_core ARCHIVE DESTINATION lib)
install(DIRECTORY include/ DESTINATION include)
