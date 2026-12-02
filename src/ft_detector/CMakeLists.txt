cmake_minimum_required(VERSION 3.0.2)
project(ft_detector)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  sensor_msgs
  std_msgs
  image_transport
  cv_bridge
)
find_package(OpenCV REQUIRED)

catkin_package(
  CATKIN_DEPENDS roscpp sensor_msgs std_msgs image_transport cv_bridge
)

include_directories(
  ${catkin_INCLUDE_DIRS}
  ${OpenCV_INCLUDE_DIRS}
  include
)

add_executable(ft_detector_node
  src/detector_node.cpp
)
target_link_libraries(ft_detector_node
  ${catkin_LIBRARIES}
  ${OpenCV_LIBS}
)
