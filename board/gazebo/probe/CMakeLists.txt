cmake_minimum_required(VERSION 3.22)

project(gz_x500_step LANGUAGES CXX)

find_package(gz-sim 10 REQUIRED)

add_executable(gz_x500_step gz_x500_step.cpp)
target_compile_features(gz_x500_step PRIVATE cxx_std_17)
target_link_libraries(gz_x500_step PRIVATE gz-sim::gz-sim)

if(CMAKE_CXX_COMPILER_ID MATCHES "Clang|GNU")
  target_compile_options(gz_x500_step PRIVATE -Wall -Wextra -Wpedantic)
endif()
