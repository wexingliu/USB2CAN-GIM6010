cmake_minimum_required(VERSION 3.16)
project(ze300_can_only LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

add_executable(ze300_can_cli
  app/main.cpp
  src/ze300_mit_controller.cpp
)

target_include_directories(ze300_can_cli
  PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/include
)

target_compile_options(ze300_can_cli PRIVATE -Wall -Wextra -Wpedantic)
target_link_libraries(ze300_can_cli PRIVATE usb_can)
