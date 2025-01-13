cmake_minimum_required(VERSION 3.1.3)
project(mimik_task_msgs)

set(MSG_DEPS
  std_msgs
  moveit_task_constructor_msgs)

find_package(catkin REQUIRED COMPONENTS
  message_generation
  ${MSG_DEPS}
)

# ROS messages, services and actions
add_message_files(DIRECTORY msg FILES
  CartesianPDGains.msg
  CartesianPIDGains.msg
  FziCartesianControllerConfig.msg
  MtcContainer.msg
  MtcStage.msg
  MtcTask.msg
  Payload.msg
  PDGains.msg
  PIDGains.msg
)

generate_messages(DEPENDENCIES ${MSG_DEPS})

catkin_package(
  CATKIN_DEPENDS
    message_runtime
)
