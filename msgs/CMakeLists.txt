cmake_minimum_required(VERSION 3.1.3)
project(mimik_task_msgs)

set(MSG_DEPS std_msgs)

find_package(catkin REQUIRED COMPONENTS
  message_generation
  ${MSG_DEPS}
)

# ROS messages, services and actions
add_message_files(DIRECTORY msg FILES
  PDGains.msg
  PIDGains.msg
  CartesianPDGains.msg
  CartesianPIDGains.msg
)

generate_messages(DEPENDENCIES ${MSG_DEPS})

catkin_package(
  CATKIN_DEPENDS
    message_runtime
)
