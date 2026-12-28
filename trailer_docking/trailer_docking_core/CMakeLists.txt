cmake_minimum_required(VERSION 3.16)
project(trailer_docking_core)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# ---------------- 依赖 ----------------
find_package(Eigen3 REQUIRED)
find_package(ament_cmake REQUIRED)

# 可选：onnxruntime（开发机/宿主推理）
find_package(onnxruntime QUIET)
if(onnxruntime_FOUND)
  add_definitions(-DTRAILER_DOCKING_USE_ONNX)
  message(STATUS "onnxruntime found: building OnnxPerception")
else()
  message(STATUS "onnxruntime not found: skipping OnnxPerception (OK on dev machines)")
endif()

# 可选：TensorRT（Orin 部署）
# find_package(TensorRT QUIET)  # 暂不启用，避免开发机编译失败

# ---------------- 核心库 ----------------
add_library(${PROJECT_NAME} SHARED
  src/kinematics.cpp
  src/perception.cpp
  src/planner.cpp
  src/controller.cpp
  src/fsm.cpp
)

target_include_directories(${PROJECT_NAME}
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
  PRIVATE
    src
)

target_link_libraries(${PROJECT_NAME}
  PUBLIC
    Eigen3::Eigen
)

if(onnxruntime_FOUND)
  target_link_libraries(${PROJECT_NAME}
    PRIVATE
      onnxruntime
  )
endif()

# ---------------- 安装 ----------------
install(
  DIRECTORY include/
  DESTINATION include
)

install(
  TARGETS ${PROJECT_NAME}
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(Eigen3)
ament_package()
