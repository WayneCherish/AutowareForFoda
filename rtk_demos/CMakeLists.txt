cmake_minimum_required(VERSION 3.8)
project(rtk_demos)

find_package(ament_cmake REQUIRED)

install(DIRECTORY launch config rviz scripts maps
  DESTINATION share/${PROJECT_NAME}
  OPTIONAL
)

ament_package()
