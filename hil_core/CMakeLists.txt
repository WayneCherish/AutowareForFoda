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
  src/vehicle_config_loader.cpp
)
target_include_directories(hil_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_compile_options(hil_core PRIVATE -Wall -Wextra)

# Install
include(CMakePackageConfigHelpers)

add_library(hil_core::hil_core ALIAS hil_core)

install(TARGETS hil_core
  EXPORT hil_coreTargets
  ARCHIVE DESTINATION lib
)
install(DIRECTORY include/ DESTINATION include)

install(EXPORT hil_coreTargets
  FILE hil_coreTargets.cmake
  NAMESPACE hil_core::
  DESTINATION lib/cmake/hil_core
)

file(WRITE "${CMAKE_CURRENT_BINARY_DIR}/hil_coreConfig.cmake"
  "include(\"\${CMAKE_CURRENT_LIST_DIR}/hil_coreTargets.cmake\")\n"
)
install(FILES "${CMAKE_CURRENT_BINARY_DIR}/hil_coreConfig.cmake"
  DESTINATION lib/cmake/hil_core
)
install(DIRECTORY config/ DESTINATION config)
