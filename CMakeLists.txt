cmake_minimum_required(VERSION 3.10)
project(kinect_humanoid_bridge)

# C++ Standard
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# Build type
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

# Compiler flags
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -Wall -Wextra")
set(CMAKE_CXX_FLAGS_DEBUG "-g -O0")
set(CMAKE_CXX_FLAGS_RELEASE "-O3 -DNDEBUG")

##############################################
# Dependencies
##############################################

# ROS2
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)

# NiTE2
find_path(NiTE2_INCLUDE_DIR
  NAMES NiTE.h
  PATHS
    /usr/local/include/NiTE-Linux-x64-2.2/Include
    /usr/local/include/nite2
    /usr/include/nite2
    ~/src/NiTE-Linux-x64-2.2/Include
    $ENV{HOME}/src/NiTE-Linux-x64-2.2/Include
)

find_library(NiTE2_LIBRARY
  NAMES NiTE2 libNiTE2.so
  PATHS
    /usr/local/lib
    /usr/lib
    /usr/lib/x86_64-linux-gnu
    ~/src/NiTE-Linux-x64-2.2/Redist
    $ENV{HOME}/src/NiTE-Linux-x64-2.2/Redist
)

if(NOT NiTE2_INCLUDE_DIR OR NOT NiTE2_LIBRARY)
  message(FATAL_ERROR "NiTE2 not found! Please install NiTE2.")
endif()

message(STATUS "Found NiTE2:")
message(STATUS "  Include: ${NiTE2_INCLUDE_DIR}")
message(STATUS "  Library: ${NiTE2_LIBRARY}")

# OpenNI2 (required by NiTE2)
find_package(PkgConfig REQUIRED)
pkg_check_modules(OpenNI2 REQUIRED libopenni2)

##############################################
# Build
##############################################

include_directories(
  include
  ${NiTE2_INCLUDE_DIR}
  ${OpenNI2_INCLUDE_DIRS}
)

# Main tracker library
add_library(${PROJECT_NAME} SHARED
  src/kinect_tracker.cpp
  src/ros_publisher.cpp
)

ament_target_dependencies(${PROJECT_NAME}
  rclcpp
  std_msgs
  sensor_msgs
  geometry_msgs
)

target_link_libraries(${PROJECT_NAME}
  ${NiTE2_LIBRARY}
  ${OpenNI2_LIBRARIES}
)

# Executable
add_executable(kinect_tracker_node
  src/main.cpp
)

ament_target_dependencies(kinect_tracker_node
  rclcpp
  std_msgs
  sensor_msgs
  geometry_msgs
)

target_link_libraries(kinect_tracker_node
  ${PROJECT_NAME}
)

##############################################
# Install
##############################################

install(TARGETS ${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(TARGETS kinect_tracker_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include
)

install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/rosbag_to_npz.py
  scripts/visualize_data.py
  DESTINATION lib/${PROJECT_NAME}
)

##############################################
# Export
##############################################

ament_export_include_directories(include)
ament_export_libraries(${PROJECT_NAME})
ament_export_dependencies(
  rclcpp
  std_msgs
  sensor_msgs
  geometry_msgs
)

ament_package()
