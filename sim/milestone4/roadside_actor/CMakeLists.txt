cmake_minimum_required(VERSION 3.16)
project(sly_roadside_walk)
find_package(gz-sim8 REQUIRED)
find_package(gz-plugin2 REQUIRED COMPONENTS register)
add_library(sly_roadside_walk SHARED roadside_walk.cc)
target_compile_features(sly_roadside_walk PRIVATE cxx_std_17)
target_link_libraries(sly_roadside_walk PRIVATE gz-sim8::gz-sim8 gz-plugin2::register)

