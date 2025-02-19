cmake_minimum_required(VERSION 3.0.2)
project(engineerium_glueing)

find_package(catkin REQUIRED COMPONENTS
  rospy
  rviz
  moveit_commander
  moveit_ros_planning_interface
  std_msgs
  geometry_msgs
)

# use setup.py
#catkin_python_setup()

# catkin_package(
#   INCLUDE_DIRS include
#   LIBRARIES engineerium_glueing
#   CATKIN_DEPENDS rospy std_msgs moveit_commander moveit_ros_planning_interface
# )

# include_directories(
# # include
#   ${catkin_INCLUDE_DIRS}
# )

#############
## Install ##
#############

# Mark executable scripts (Python etc.) for installation
# catkin_install_python(PROGRAMS
#   src/scripts/glueing.py
#   DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
# )