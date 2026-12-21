cmake_minimum_required(VERSION 3.8)
project(gate_perception)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(OpenCV REQUIRED)

# TensorRT 仅在 Orin/带 GPU 环境存在；开发机无 TRT 时跳过 C++ 节点，
# 只安装 Python 原型节点，保证 colcon build 不因缺依赖失败。
find_package(TensorRT QUIET)

# ---------------- C++ TensorRT 节点（Orin 部署版） ----------------
if(TensorRT_FOUND)
  add_executable(gate_detector_trt src/gate_detector_trt_node.cpp)
  target_include_directories(gate_detector_trt PRIVATE src ${OpenCV_INCLUDE_DIRS})
  target_link_libraries(gate_detector_trt ${OpenCV_LIBS})
  ament_target_dependencies(gate_detector_trt
    rclcpp
    sensor_msgs
    std_msgs
    std_srvs
    cv_bridge
  )
  target_link_libraries(gate_detector_trt nvinfer)
  install(TARGETS gate_detector_trt
    DESTINATION lib/${PROJECT_NAME}
  )
else()
  message(STATUS "TensorRT not found: skipping gate_detector_trt (OK on dev machines)")
endif()

# ---------------- Python 原型节点 ----------------
install(PROGRAMS
  scripts/gate_detector_node.py
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
