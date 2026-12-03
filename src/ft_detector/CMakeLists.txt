cmake_minimum_required(VERSION 3.0.2)
project(ft_detector)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  sensor_msgs
  std_msgs
  image_transport
  cv_bridge
  dynamic_reconfigure
  geometry_msgs
  tf2
  tf2_ros
  ft_detection
)
find_package(OpenCV REQUIRED)

generate_dynamic_reconfigure_options(
  cfg/ArmorDetector.cfg
)

catkin_package(
  CATKIN_DEPENDS roscpp sensor_msgs std_msgs image_transport cv_bridge dynamic_reconfigure
                 geometry_msgs tf2 tf2_ros ft_detection
)

include_directories(
  ${catkin_INCLUDE_DIRS}
  ${OpenCV_INCLUDE_DIRS}
  include
)

add_executable(ft_detector_node
  src/detector_node.cpp
  src/armor_detector.cpp
  src/pnp_solver.cpp
)
add_dependencies(ft_detector_node
  ${${PROJECT_NAME}_EXPORTED_TARGETS}
  ${catkin_EXPORTED_TARGETS}
)
target_link_libraries(ft_detector_node
  ${catkin_LIBRARIES}
  ${OpenCV_LIBS}
)
