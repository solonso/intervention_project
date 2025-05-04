cmake_minimum_required(VERSION 2.8.3)

project(intervention_project)


find_package(catkin REQUIRED COMPONENTS
  rospy
  std_msgs
  geometry_msgs
  message_generation
)


# add_service_files(
# FILES
# intervention.srv
# )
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
  CATKIN_DEPENDS message_runtime std_msgs geometry_msgs
)
