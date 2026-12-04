cmake_minimum_required(VERSION 3.0.2)
project(ra_track)

set(CMAKE_EXPORT_COMPILE_COMMANDS 1)
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -O3")
set(CMAKE_CXX_STANDARD 17)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

## Find system dependencies
find_package(Eigen3 REQUIRED)
find_package(PCL 1.10 REQUIRED COMPONENTS common io search kdtree segmentation)
find_package(OpenMP)

## Collect Catkin components
set(catkin_components
  roscpp
  roslib
  std_msgs
  nav_msgs
  geometry_msgs
  sensor_msgs
  tf
  tf2
  tf2_ros
  tf2_eigen
  pcl_ros
  message_generation
  dynamic_reconfigure
  f110_msgs
)

## Find Catkin packages
find_package(catkin REQUIRED COMPONENTS ${catkin_components})

## Generate messages
add_message_files(
  FILES
  HeightMap.msg
  SlopeMap.msg
)

generate_messages(
  DEPENDENCIES
  std_msgs
  nav_msgs
  geometry_msgs
)

## Generate dynamic_reconfigure headers
generate_dynamic_reconfigure_options(
  cfg/Detection.cfg
  cfg/Tracking.cfg
  cfg/MapConversion.cfg
)

## Catkin package configuration
catkin_package(
  CATKIN_DEPENDS message_runtime dynamic_reconfigure
)


## Include directories
include_directories(
  ${catkin_INCLUDE_DIRS}
  ${EIGEN3_INCLUDE_DIR}
)

## Build the direct map conversion node
add_executable(map_node src/map_node.cpp)
add_dependencies(map_node ${catkin_EXPORTED_TARGETS} ${${PROJECT_NAME}_EXPORTED_TARGETS} ${PROJECT_NAME}_gencfg)
target_include_directories(map_node PRIVATE ${PCL_INCLUDE_DIRS})
target_link_libraries(
  map_node
  ${catkin_LIBRARIES}
  ${PCL_LIBRARIES}
)

## Build the detection node
add_executable(detection_node src/detection_node.cpp)
add_dependencies(detection_node ${catkin_EXPORTED_TARGETS} ${${PROJECT_NAME}_EXPORTED_TARGETS} ${PROJECT_NAME}_gencfg)
target_include_directories(detection_node PRIVATE ${PCL_INCLUDE_DIRS})
target_link_libraries(
  detection_node
  ${catkin_LIBRARIES}
  ${PCL_LIBRARIES}
)
# OpenMP parallelizes the per-scan height-filter loop (the hot spot). Optional:
# without it the #pragma omp is ignored and the loop runs serially (still correct).
if(OpenMP_CXX_FOUND)
  target_link_libraries(detection_node OpenMP::OpenMP_CXX)
endif()

## Python scripts
catkin_install_python(PROGRAMS
  scripts/raceline_publisher.py
  scripts/bounds_publisher.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

## Build the RA-Track tracking node
add_executable(ra_track_node src/ra_track_node.cpp)
add_dependencies(ra_track_node ${catkin_EXPORTED_TARGETS} ${${PROJECT_NAME}_EXPORTED_TARGETS} ${PROJECT_NAME}_gencfg)
target_link_libraries(
  ra_track_node
  ${catkin_LIBRARIES}
)

