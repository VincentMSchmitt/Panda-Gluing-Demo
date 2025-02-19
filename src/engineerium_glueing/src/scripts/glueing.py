#!/usr/bin/env python3

# Copyright (C) 2025 Vincent Schmitt - All Rights Reserved
# You may use, distribute and modify this code under the
# terms of the Educational Community License (ECL), Version 2.0.
# 
# You should have received a copy of the ECL license with
# this file. If not, please write to: schmittv@hs-pforzheim.de,
# or visit: https://opensource.org/licenses/ECL-2.0

import sys
import rospy
import moveit_commander

from glueing_processes import assamble, disassamble, spawn_objects
from glueing_updater import GlueingUpdater
from glueing_mesh_spawner import MeshSpawner
from glueing_panda_arm import PandaArm
from glueing_panda_hand import PandaHand

# TODO: Add MQTT and its Functionality
# TODO: Add Support for Gazebo

def main(arm_group_name, hand_group_name):
    try:
        # Init rospy
        rospy.init_node("glueing", anonymous=True)
        rospy.loginfo("Glueing: Initialising...")

        # MoveIt setup
        moveit_commander.roscpp_initialize(sys.argv)
        move_group = moveit_commander.MoveGroupCommander(arm_group_name)
        hand_group = moveit_commander.MoveGroupCommander(hand_group_name)
        scene = moveit_commander.PlanningSceneInterface(synchronous=True)

        panda_arm = PandaArm(move_group, moveit_commander.RobotCommander(), scene)
        panda_hand = PandaHand(hand_group, moveit_commander.RobotCommander(), scene)
        updater = GlueingUpdater()
        rospy.loginfo("Glueing: Initialising process complete.") 

        # spawn objects
        ms = MeshSpawner(scene)
        objects = spawn_objects(ms)
        rospy.loginfo("Glueing: Initial model spawning completed.")

        # Setup callback for param changes (1 Hz)
        updater.last_velocity_scaling = None
        updater.last_acceleration_scaling = None
        rospy.Timer(rospy.Duration(1.0), lambda event: updater.check_params_callback(event, move_group))

        # configure vel/acc
        updater.update_scaling_factors(move_group, 
                                       rospy.get_param("glueing/velocity_scaling"), 
                                       rospy.get_param("glueing/acceleration_scaling"))

        # Main loop
        while not rospy.is_shutdown():
            assamble(panda_arm, panda_hand, ms, scene, **objects)
            disassamble(panda_arm, panda_hand, ms, scene, **objects)
        
    except rospy.ROSInterruptException:
        rospy.logwarn("Glueing: ROS Interrupt received, shutting down.")
    except Exception as e:
        rospy.logfatal(f"Glueing: Unexpected error recieved: {e}")

    # Shutdown
    ms.remove_all_objects()
    rospy.loginfo("Glueing: Logging off.")
    moveit_commander.roscpp_shutdown()



if __name__ == "__main__":
    # names of the manipulator groups (defined in the urdf of the panda_moveit_config package)
    arm_group_name = "panda_arm"
    hand_group_name = "panda_hand"

    main(arm_group_name, hand_group_name)