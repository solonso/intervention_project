cmake_minimum_required(VERSION 2.8.3)

project(intervention_project)



find_package(catkin REQUIRED COMPONENTS
 
  rospy
  std_msgs
  message_generation
)


# add_service_files(
# FILES
# intervention.srv
# )

generate_messages(
DEPENDENCIES
std_msgs
)
