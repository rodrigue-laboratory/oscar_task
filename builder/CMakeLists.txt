cmake_minimum_required(VERSION 2.8.3)
project(oscar_task_builder)

set(CMAKE_CXX_STANDARD 17)

find_package(catkin REQUIRED
  roscpp
  robotiq_ft_sensor
  robotiq_2f_gripper_control
  cartesian_controller_base
  oscar_task_core
  oscar_task_msgs
  moveit_task_constructor_core
  ros_pipette_tool
  task_space_feedback
  sodf
  ur_msgs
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
    oscar_task_core
    oscar_task_msgs
    moveit_task_constructor_core
    ros_pipette_tool
    task_space_feedback
    sodf
    ur_msgs
)


include_directories(
  include
  ${catkin_INCLUDE_DIRS}
)

add_library(${PROJECT_NAME}
  src/predicates.cpp
  src/stage_wrapper.cpp
  src/pause.cpp
  src/timeout.cpp

  src/primitive/grasp_object.cpp
  src/primitive/insert_object.cpp
  src/primitive/approach_retreat.cpp
  src/primitive/approach_retreat_simple.cpp

  src/robot/cartesian_feedback.cpp
  src/robot/controller_manager.cpp
  src/robot/fzi_cartesian_controllers.cpp
  src/robot/passthrough_controllers.cpp
  src/robot/move_to_solution.cpp
  src/robot/ur_robot_controllers.cpp

  src/tool/biorad_thermocycler_t100.cpp
  src/tool/robotiq_gripper_2f140.cpp
  src/tool/robotiq_sensor_ft300.cpp
  src/tool/udes_pipette_p200.cpp

  src/system/apply_wrench.cpp
  src/system/aspirate_liquid.cpp
  src/system/forward_pipette_sequence.cpp
  src/system/insert.cpp
  src/system/grasp.cpp
  src/system/push_button.cpp
  src/system/spread.cpp

  src/sodf/backlight_module.cpp
  src/sodf/electrophoresis.cpp
  src/sodf/newport.cpp
  src/sodf/petri.cpp
  src/sodf/pcr.cpp
  src/sodf/reservoir.cpp
  src/sodf/thermocycler.cpp
  src/sodf/tip.cpp
  src/sodf/tube.cpp
  src/sodf/sodf_to_moveit.cpp
  src/sodf/spreader.cpp
  src/sodf/stylus.cpp


  src/controllers/fzi_force_backend.cpp
  src/interaction/approach_retreat.cpp
  src/motion/approach_retreat.cpp
  src/semantic/insert_tip.cpp
  src/semantic/aspirate_liquid.cpp
  src/semantic/dispense_liquid.cpp
  src/semantic/eject_tip.cpp
  src/semantic/forward_pipette_sequence.cpp
)

install(TARGETS
  ${PROJECT_NAME}
  LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)
