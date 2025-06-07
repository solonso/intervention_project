cmake_minimum_required(VERSION 2.8.3)

project(intervention_project)

find_package(catkin REQUIRED COMPONENTS
  nav_msgs
  rospy
  std_msgs
  sensor_msgs
  cv_bridge
  geometry_msgs
  message_generation
  roscpp
  pcl_ros
)

add_message_files(
  FILES
  ArucoPose.msg
)

generate_messages(
  DEPENDENCIES
  std_msgs
  geometry_msgs
)

catkin_package(
  CATKIN_DEPENDS message_runtime std_msgs geometry_msgs rospy sensor_msgs cv_bridge pcl_ros roscpp
)

include_directories(
  ${catkin_INCLUDE_DIRS}
)

catkin_install_python(PROGRAMS
  src/path_explore_tree_node.py
  path_sensors/path_pointcloud_node.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)


install(DIRECTORY
  launch
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)

add_executable(intervention_cloud_filter_node path_utils/path_cloud_filter_node.cpp)
target_link_libraries(intervention_cloud_filter_node ${catkin_LIBRARIES})

