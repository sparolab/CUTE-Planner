cmake_minimum_required(VERSION 3.0.2)
project(terrain_travel)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  sensor_msgs
  grid_map_ros
  grid_map_msgs
  pcl_ros
  pcl_conversions
  grid_map_filters
  grid_map_core
  grid_map_cv
  message_filters
)

find_package(OpenCV REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(PCL REQUIRED)

catkin_package()

include_directories(
  ${catkin_INCLUDE_DIRS}
  ${PCL_INCLUDE_DIRS}
  ${OpenCV_INCLUDE_DIRS}
)

add_executable(heuristic_travel src/heuristic_travel.cpp)
target_link_libraries(heuristic_travel
  ${catkin_LIBRARIES}
  ${PCL_LIBRARIES}
  ${OpenCV_INCLUDE_DIRS}
)

