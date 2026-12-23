cmake_minimum_required(VERSION 3.16)
project(hil_transport VERSION 0.1.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

add_library(hil_transport STATIC
  src/udp_transport.cpp
)
target_include_directories(hil_transport PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_compile_options(hil_transport PRIVATE -Wall -Wextra)

# Unit test
add_executable(test_protocol test/test_protocol.cpp)
target_link_libraries(test_protocol PRIVATE hil_transport)

enable_testing()
add_test(NAME protocol COMMAND test_protocol)

install(TARGETS hil_transport ARCHIVE DESTINATION lib)
install(DIRECTORY include/ DESTINATION include)
