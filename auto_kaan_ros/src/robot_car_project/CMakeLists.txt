cmake_minimum_required(VERSION 3.0.2)
project(robot_car_project)

find_package(catkin REQUIRED COMPONENTS
  rospy
  std_msgs
  geometry_msgs
  sensor_msgs
)

catkin_package(
  CATKIN_DEPENDS rospy std_msgs geometry_msgs sensor_msgs
)

include_directories(
  ${catkin_INCLUDE_DIRS}
)

catkin_install_python(PROGRAMS
  scripts/motor_driver.py
  scripts/autonomous_control.py
  scripts/keyboard_control.py
  scripts/navigation_control.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY launch/ rviz/
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)
