cmake_minimum_required(VERSION 3.0.2)
project(ur10_fiber_draping)

find_package(catkin REQUIRED COMPONENTS
  geometry_msgs
  sensor_msgs
  std_msgs
  message_generation
)

find_package(Python3 REQUIRED COMPONENTS Interpreter)

catkin_python_setup()

add_message_files(
  FILES
  Trajectory.msg
)

add_service_files(
  FILES
  TrajectoriesService.srv
  DrapingService.srv
)

generate_messages(
  DEPENDENCIES
  geometry_msgs
  sensor_msgs
  std_msgs
)

catkin_package(
  DEPENDS Python3 numpy
  CATKIN_DEPENDS geometry_msgs sensor_msgs std_msgs message_runtime
)

include_directories(
  ${catkin_INCLUDE_DIRS}
)

install(FILES
  launch/foam_mold_draping.launch
  launch/printed_mold_draping.launch
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/launch
)

install(PROGRAMS
  scripts/trajectories_server_foam_mold.py
  scripts/draping_server_foam_mold.py
  scripts/draping_client_foam_mold.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY src/ur10_fiber_draping/
  DESTINATION ${CATKIN_PACKAGE_PYTHON_DESTINATION}/ur10_fiber_draping
)
