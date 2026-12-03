cmake_minimum_required(VERSION 3.0.2)
project(ft_tracker)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  std_msgs
  geometry_msgs
  visualization_msgs
  ft_detection
  message_generation
)
find_package(OpenCV REQUIRED)

add_message_files(FILES Track.msg)
generate_messages(DEPENDENCIES std_msgs geometry_msgs)
catkin_package(
  CATKIN_DEPENDS roscpp std_msgs geometry_msgs visualization_msgs ft_detection message_runtime
)

include_directories(${catkin_INCLUDE_DIRS} ${OpenCV_INCLUDE_DIRS} include)

add_executable(ft_tracker_node
  src/tracker_node.cpp
  src/alpha_beta_tracker.cpp
)
add_dependencies(ft_tracker_node ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})
target_link_libraries(ft_tracker_node ${catkin_LIBRARIES} ${OpenCV_LIBS})
