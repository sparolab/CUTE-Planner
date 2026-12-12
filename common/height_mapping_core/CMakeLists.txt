cmake_minimum_required(VERSION 3.8)
project(height_mapping_core)
# ROS-free height map core of CUTE-Planner's height mapping (Ikhyeon Cho). Builds in a catkin (ROS 1) or an
# ament (ROS 2) workspace: the sources are the same, only the packaging differs.
set(CMAKE_CXX_STANDARD 17)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
find_package(PCL REQUIRED COMPONENTS common filters)
set(SOURCES src/HeightMap.cpp src/KalmanEstimator.cpp src/MovingAverageEstimator.cpp
            src/StatMeanEstimator.cpp src/FastHeightFilter.cpp)

if("$ENV{ROS_VERSION}" STREQUAL "1")
  find_package(catkin REQUIRED COMPONENTS grid_map_core)
  catkin_package(INCLUDE_DIRS include LIBRARIES ${PROJECT_NAME} CATKIN_DEPENDS grid_map_core)
  add_library(${PROJECT_NAME} ${SOURCES})
  target_include_directories(${PROJECT_NAME} PUBLIC include ${PCL_INCLUDE_DIRS} ${catkin_INCLUDE_DIRS})
  target_link_libraries(${PROJECT_NAME} ${PCL_LIBRARIES} ${catkin_LIBRARIES})
  install(TARGETS ${PROJECT_NAME} LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
          ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION})
  install(DIRECTORY include/ DESTINATION ${CATKIN_GLOBAL_INCLUDE_DESTINATION})
else()
  find_package(ament_cmake REQUIRED)
  find_package(grid_map_core REQUIRED)
  add_library(${PROJECT_NAME} SHARED ${SOURCES})
  target_include_directories(${PROJECT_NAME} PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include> $<INSTALL_INTERFACE:include> ${PCL_INCLUDE_DIRS})
  target_link_libraries(${PROJECT_NAME} ${PCL_LIBRARIES})
  ament_target_dependencies(${PROJECT_NAME} grid_map_core)
  install(TARGETS ${PROJECT_NAME} EXPORT export_${PROJECT_NAME}
    LIBRARY DESTINATION lib ARCHIVE DESTINATION lib RUNTIME DESTINATION bin)
  install(DIRECTORY include/ DESTINATION include)
  ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
  ament_export_dependencies(grid_map_core PCL)
  ament_package()
endif()
