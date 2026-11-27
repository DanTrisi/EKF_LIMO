cmake_minimum_required(VERSION 3.0.2)
project(rpa_kalman)

# ROS One on Ubuntu 24.04 and libpointmatcher need C++17
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

## ROS packages
find_package(catkin REQUIRED COMPONENTS
  geometry_msgs
  nav_msgs
  roscpp
  sensor_msgs
  tf2_eigen
  tf2_ros
  tf
)

## System libraries
find_package(Eigen3 REQUIRED)
find_package(libpointmatcher REQUIRED)

catkin_package()

include_directories(
  include
  ${catkin_INCLUDE_DIRS}
  ${EIGEN3_INCLUDE_DIR}
)

## Single node: /odom -> prediction, /limo/scan -> ICP -> update
add_executable(kalman_node src/kalman_node.cpp)
target_include_directories(kalman_node PRIVATE ${libpointmatcher_INCLUDE_DIRS})
target_link_libraries(kalman_node
  ${catkin_LIBRARIES}
  ${libpointmatcher_LIBRARIES}
)
