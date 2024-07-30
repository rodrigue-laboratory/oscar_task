cmake_minimum_required(VERSION 2.8.3)
project(mimik_task_execution)

set(CMAKE_CXX_STANDARD 17)

find_package(catkin REQUIRED
  roscpp
  robotiq_ft_sensor
  robotiq_2f_gripper_control
  cartesian_controller_base
  cartesian_force_controller
  mimik_task_builder
  ros_robotic_tools
  task_space_feedback
  eigen_conversions
)

catkin_package(
  LIBRARIES
    ${PROJECT_NAME}
  INCLUDE_DIRS
    include
  CATKIN_DEPENDS
    roscpp
    robotiq_ft_sensor
    robotiq_2f_gripper_control
    cartesian_controller_base
    cartesian_force_controller
    mimik_task_builder
    ros_robotic_tools
    task_space_feedback
    eigen_conversions
)

include_directories(
  include
  ${catkin_INCLUDE_DIRS}
)

add_library(${PROJECT_NAME}
  src/controller_manager.cpp
  src/pause.cpp
  src/task_manager.cpp
  src/timeout.cpp
  src/robot/mtc_execute_task_solution.cpp
  src/robot/fzi_cartesian_controllers.cpp
  src/robot/cartesian_feedback.cpp
  src/robot/move_to_solution.cpp
  src/robot/ur_robot_controllers.cpp
  src/tool/robotiq_gripper_2f140.cpp
  src/tool/robotiq_sensor_ft300.cpp
  src/tool/mimik_pipette_p200.cpp
)

install(TARGETS
  ${PROJECT_NAME}
  LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)
