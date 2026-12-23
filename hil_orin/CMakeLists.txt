cmake_minimum_required(VERSION 3.16)
project(hil_orin VERSION 0.1.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# hil_core and hil_transport are sibling packages
add_subdirectory(../hil_core ${CMAKE_CURRENT_BINARY_DIR}/hil_core)
add_subdirectory(../hil_transport ${CMAKE_CURRENT_BINARY_DIR}/hil_transport)

add_executable(hil_main src/hil_main.cpp)
target_include_directories(hil_main PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/../hil_core/include
  ${CMAKE_CURRENT_SOURCE_DIR}/../hil_transport/include
)
target_link_libraries(hil_main PRIVATE
  hil_core
  hil_transport
  pthread
)
target_compile_options(hil_main PRIVATE -Wall -Wextra)

install(TARGETS hil_main DESTINATION bin)
