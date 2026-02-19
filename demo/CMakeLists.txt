cmake_minimum_required(VERSION 3.1.3)
project(oscar_task_demo)

set(CMAKE_CXX_STANDARD 17)

find_package(google_cloud_cpp_vision REQUIRED)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  robotiq_ft_sensor
  robotiq_2f_gripper_control
  cartesian_controller_base
  oscar_task_builder
  oscar_task_execution
  oscar_vision
  moveit_ros_planning_interface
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
    oscar_task_builder
    oscar_task_execution
    oscar_vision
    moveit_ros_planning_interface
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

# demo(alpha_protocol)
# demo(beta_protocol)
# demo(gamma_protocol)
demo(gamma_protocol_sampled)

install(DIRECTORY launch config
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)
