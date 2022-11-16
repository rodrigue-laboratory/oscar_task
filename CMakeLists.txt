cmake_minimum_required(VERSION 2.8.3)
project(mimic_task_space)

find_package(catkin REQUIRED
  roscpp
  robotiq_ft_sensor
  cartesian_controller_base
)

catkin_package(
  CATKIN_DEPENDS
    roscpp
    robotiq_ft_sensor
    cartesian_controller_base
)

set(CMAKE_CXX_STANDARD 14)

include_directories(${catkin_INCLUDE_DIRS})

add_executable(open_lid_biorad_t100 src/open_lid_biorad_t100.cpp)
target_link_libraries(open_lid_biorad_t100 ${catkin_LIBRARIES})

add_executable(close_lid_biorad_t100 src/close_lid_biorad_t100.cpp)
target_link_libraries(close_lid_biorad_t100 ${catkin_LIBRARIES})

install(TARGETS
  open_lid_biorad_t100
  close_lid_biorad_t100
  LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)
