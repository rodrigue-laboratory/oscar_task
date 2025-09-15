cmake_minimum_required(VERSION 2.8.3)
project(mimik_task_core)

set(CMAKE_CXX_STANDARD 17)

find_package(catkin REQUIRED
  roscpp
)

catkin_package(
  INCLUDE_DIRS
    include
  CATKIN_DEPENDS
    roscpp
)


include_directories(
  include
  ${catkin_INCLUDE_DIRS}
)

install(
  DIRECTORY include/${PROJECT_NAME}/
  DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION}
)
