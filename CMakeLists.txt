cmake_minimum_required(VERSION 2.8.3)
project(mimik_task_space)

set(CMAKE_CXX_STANDARD 17)

find_package(catkin REQUIRED
  roscpp
  robotiq_ft_sensor
  robotiq_2f_gripper_control
  cartesian_controller_base
  message_generation
  moveit_benchmark_suite_mtc
  ros_robotic_tools
  task_space_feedback
)

# ROS messages, services and actions
add_message_files(DIRECTORY msg FILES
  PDGains.msg
  PIDGains.msg
  CartesianPDGains.msg
  CartesianPIDGains.msg
)

generate_messages()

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
    moveit_benchmark_suite_mtc
    ros_robotic_tools
    task_space_feedback
    message_runtime
)


include_directories(
  include
  ${catkin_INCLUDE_DIRS}
)

add_library(${PROJECT_NAME}
  src/mtc/biorad/mtc_thermal_cycler_t100.cpp
  src/mtc/robotiq/mtc_gripper_2f140.cpp
  src/mtc/robotiq/mtc_sensor_fts300.cpp
  src/mtc/grasp_object.cpp
  src/mtc/mimik/pipette_p200.cpp
  src/mtc/insert_object.cpp
  src/mtc/approach_retreat.cpp
  src/mtc/utils.cpp
  src/mtc/fzi_cartesian_controllers.cpp
  src/mtc/cartesian_feedback.cpp
  src/mtc/controller_manager.cpp
  src/mtc/robot_joint_controller.cpp
  src/mtc/post_move_to_joint.cpp
  src/mtc/predicates.cpp

  src/controllers/controller_manager.cpp
  src/controllers/execute_task.cpp
  src/controllers/robot/mtc_execute_task_solution.cpp
  src/controllers/robot/fzi_cartesian_controllers.cpp
  src/controllers/robot/plan_execute_joint_interpolation.cpp
  src/controllers/tool/robotiq_2f140_gripper.cpp
  src/controllers/tool/robotiq_fts300_sensor.cpp
  src/controllers/feedback/cartesian_feedback.cpp
)




add_executable(open_1st_lid_biorad_t100 src/open_1st_lid_biorad_t100.cpp)
target_link_libraries(open_1st_lid_biorad_t100 ${catkin_LIBRARIES})

add_executable(close_1st_lid_biorad_t100 src/close_1st_lid_biorad_t100.cpp)
target_link_libraries(close_1st_lid_biorad_t100 ${catkin_LIBRARIES})

add_executable(pickplace_pcr_thermocycler src/pickplace_pcr_thermocycler.cpp)
target_link_libraries(pickplace_pcr_thermocycler ${catkin_LIBRARIES})
target_compile_features(pickplace_pcr_thermocycler PRIVATE cxx_std_17)

add_executable(circ_open_thermocycler src/circ_open_thermocycler.cpp)
target_link_libraries(circ_open_thermocycler ${catkin_LIBRARIES})
target_compile_features(circ_open_thermocycler PRIVATE cxx_std_17)

add_executable(open_lid_biorad_t100 src/open_lid_biorad_t100.cpp)
target_link_libraries(open_lid_biorad_t100 ${PROJECT_NAME} ${catkin_LIBRARIES})
target_compile_features(open_lid_biorad_t100 PRIVATE cxx_std_17)

add_executable(close_lid_biorad_t100 src/close_lid_biorad_t100.cpp)
target_link_libraries(close_lid_biorad_t100 ${PROJECT_NAME} ${catkin_LIBRARIES})
target_compile_features(close_lid_biorad_t100 PRIVATE cxx_std_17)

add_executable(grasp_pcr_from_thermal_cycler src/grasp_pcr_from_thermal_cycler.cpp)
target_link_libraries(grasp_pcr_from_thermal_cycler ${PROJECT_NAME} ${catkin_LIBRARIES} )
target_compile_features(grasp_pcr_from_thermal_cycler PRIVATE cxx_std_17)

add_executable(navigate_touchscreen_ui src/navigate_touchscreen_ui.cpp)
target_link_libraries(navigate_touchscreen_ui ${PROJECT_NAME} ${catkin_LIBRARIES} )
target_compile_features(navigate_touchscreen_ui PRIVATE cxx_std_17)

add_executable(insert_tip_to_pipette src/insert_tip_to_pipette.cpp)
target_link_libraries(insert_tip_to_pipette ${PROJECT_NAME} ${catkin_LIBRARIES} )
target_compile_features(insert_tip_to_pipette PRIVATE cxx_std_17)

add_executable(grasp_ungrasp_stylus src/grasp_ungrasp_stylus.cpp)
target_link_libraries(grasp_ungrasp_stylus ${PROJECT_NAME} ${catkin_LIBRARIES} )
target_compile_features(grasp_ungrasp_stylus PRIVATE cxx_std_17)

add_executable(grasp_ungrasp_stylus_with_contact src/grasp_ungrasp_stylus_with_contact.cpp)
target_link_libraries(grasp_ungrasp_stylus_with_contact ${PROJECT_NAME} ${catkin_LIBRARIES} )
target_compile_features(grasp_ungrasp_stylus_with_contact PRIVATE cxx_std_17)

add_executable(dispence_1ul_to_empty_well src/dispense_1uL_to_empty_well.cpp)
target_link_libraries(dispence_1ul_to_empty_well ${catkin_LIBRARIES})
target_compile_features(dispence_1ul_to_empty_well PRIVATE cxx_std_17)

install(TARGETS
  ${PROJECT_NAME}
  open_lid_biorad_t100
  close_lid_biorad_t100
  grasp_pcr_from_thermal_cycler
  navigate_touchscreen_ui
  insert_tip_to_pipette
  grasp_ungrasp_stylus
  grasp_ungrasp_stylus_with_contact
  open_1st_lid_biorad_t100
  close_1st_lid_biorad_t100
  pickplace_pcr_thermocycler
  circ_open_thermocycler
  dispence_1ul_to_empty_well
  LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)
