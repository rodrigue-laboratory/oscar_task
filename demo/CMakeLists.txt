cmake_minimum_required(VERSION 3.1.3)
project(mimik_task_demo)

set(CMAKE_CXX_STANDARD 17)

find_package(google_cloud_cpp_vision REQUIRED)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  robotiq_ft_sensor
  robotiq_2f_gripper_control
  cartesian_controller_base
  moveit_benchmark_suite_mtc
  mimik_task_builder
  mimik_task_execution
  mimik_vision
  ros_colony_morphology
  ros_pipette_tool
  task_space_feedback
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
    mimik_task_builder
    mimik_task_execution
    mimik_vision
    moveit_benchmark_suite_mtc
    ros_colony_morphology
    ros_pipette_tool
    task_space_feedback
  DEPENDS
  google_cloud_cpp_vision
)

include_directories(include
  ${catkin_INCLUDE_DIRS}
)

add_library(${PROJECT_NAME} INTERFACE)


# declare a demo consisting of a single cpp file
function(demo name)
  add_executable(${name} src/${name}.cpp)
  add_dependencies(${name} ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})
  target_link_libraries(${name} ${PROJECT_NAME} ${catkin_LIBRARIES} google-cloud-cpp::vision)
  target_include_directories(${name} SYSTEM PUBLIC ${catkin_INCLUDE_DIRS})
  set_target_properties(${name} PROPERTIES OUTPUT_NAME ${name} PREFIX "")
  install(TARGETS ${name}
    ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
    LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
    RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
  )
endfunction()


# demo(open_1st_lid_biorad_t100)
# demo(close_1st_lid_biorad_t100)
# demo(pickplace_pcr_thermocycler)
# demo(circ_open_thermocycler)
# demo(open_lid_biorad_t100)
# demo(close_lid_biorad_t100)
# demo(grasp_pcr_from_thermocycler)
# demo(grasp_pcr_lid_from_thermocycler)
# demo(grasp_pcr_from_thermocycler_alternate)
# demo(navigate_touchscreen_ui)
# demo(insert_tip_to_pipette)
# demo(insert_tip_to_pipette_with_contact)
# demo(insert_tip_to_pipette_with_contact_simplified)
# demo(grasp_ungrasp_stylus)
# demo(grasp_ungrasp_stylus_with_contact)
# demo(grasp_ungrasp_stylus_with_contact_simplified)
# demo(grasp_ungrasp_stylus_with_contact_alternate)
# demo(dispense_liquid_to_well)
# demo(dispense_liquid_to_well_alternate)
demo(alpha_protocol)
demo(beta_protocol)
demo(spread_test)
demo(beta_protocol_panda)
demo(gamma_protocol)
demo(pick_colony)
# demo(grasp_ungrasp_stylus_open_close_thermocycler)
# demo(dispense_1uL_to_empty_well)

install(DIRECTORY launch config
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)
