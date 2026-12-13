# Out-of-tree demo that consumes the installed UTTG package, as in the
# upstream README (find_package(UTTG) + UTTG::UTTG_interface).
cmake_minimum_required(VERSION 3.21)
project(uttg_demo CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
find_package(UTTG REQUIRED)
add_executable(uttg_teleop_demo uttg_teleop_demo.cpp)
target_link_libraries(uttg_teleop_demo UTTG::UTTG_interface)
