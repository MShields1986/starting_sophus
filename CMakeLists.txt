cmake_minimum_required(VERSION 3.25)

project(starting_sophus VERSION 0.0.1
    DESCRIPTION "Tutorial pproject for working with Sophus"
                        LANGUAGES CXX)

# add_compile_options(-std=c++17)

# Set build type to Release if not already set
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Release CACHE STRING "" FORCE)
endif()
message(STATUS "CMAKE_BUILD_TYPE: ${CMAKE_BUILD_TYPE}")

# Set project wide settings
add_library(cxx_setup INTERFACE)
target_compile_options(cxx_setup INTERFACE -Wall -Wpedantic -Wextra)
target_compile_features(cxx_setup INTERFACE cxx_std_17)
target_include_directories(cxx_setup INTERFACE ${PROJECT_SOURCE_DIR})

# Reference downstream CMakeLists.txt files
add_subdirectory(${PROJECT_NAME})
add_subdirectory(executables)
