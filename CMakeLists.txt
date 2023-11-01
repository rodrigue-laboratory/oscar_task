cmake_minimum_required(VERSION 2.8.3)
project(mimik_task_space)

find_package(catkin REQUIRED
  roscpp
  robotiq_ft_sensor
  robotiq_2f_gripper_control
  cartesian_controller_base
  moveit_benchmark_suite_mtc
)

catkin_package(
  CATKIN_DEPENDS
    roscpp
    robotiq_ft_sensor
  robotiq_2f_gripper_control
    cartesian_controller_base
    moveit_benchmark_suite_mtc
)

set(CMAKE_CXX_STANDARD 14)

include_directories(${catkin_INCLUDE_DIRS})

add_executable(open_lid_biorad_t100 src/open_lid_biorad_t100.cpp)
target_link_libraries(open_lid_biorad_t100 ${catkin_LIBRARIES})

add_executable(close_lid_biorad_t100 src/close_lid_biorad_t100.cpp)
target_link_libraries(close_lid_biorad_t100 ${catkin_LIBRARIES})

add_executable(pickplace_pcr_thermocycler src/pickplace_pcr_thermocycler.cpp)
target_link_libraries(pickplace_pcr_thermocycler ${catkin_LIBRARIES})
target_compile_features(pickplace_pcr_thermocycler PRIVATE cxx_std_17)

add_executable(circ_open_thermocycler src/circ_open_thermocycler.cpp)
target_link_libraries(circ_open_thermocycler ${catkin_LIBRARIES})
target_compile_features(circ_open_thermocycler PRIVATE cxx_std_17)

install(TARGETS
  open_lid_biorad_t100
  close_lid_biorad_t100
  pickplace_pcr_thermocycler
  circ_open_thermocycler
  LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)
