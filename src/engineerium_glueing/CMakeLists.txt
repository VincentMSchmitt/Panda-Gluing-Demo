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