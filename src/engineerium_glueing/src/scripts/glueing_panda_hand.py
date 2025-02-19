#!/usr/bin/env python3

# Copyright (C) 2024 Vincent Schmitt - All Rights Reserved
# You may use, distribute and modify this code under the
# terms of the Educational Community License (ECL), Version 2.0.
# 
# You should have received a copy of the ECL license with
# this file. If not, please write to: schmittv@hs-pforzheim.de,
# or visit: https://opensource.org/licenses/ECL-2.0

import rospy
from geometry_msgs import msg

from glueing_updater import GlueingUpdater

class PandaHand(object):
    def __init__(self, move_group, robot, scene):
        super(PandaHand, self).__init__()
        
        # Class members
        self._robot = robot
        self._scene = scene
        self._move_group = move_group
        self._joint_names = self._move_group.get_active_joints()

        self._grasping_group = self._move_group.get_name()
        self._touch_links = self._robot.get_link_names(self._grasping_group)
        self._panda_hand = self._touch_links[0]



    @GlueingUpdater.auto_shutdown_check
    def move_grippers(self, 
                      amount=0.0):
        """
        Moves the grippers to a specified amount directly after planning.

        :param amount: The target closing amount in meters (default is fully closed).
        :return: True if execution succeeded, False otherwise.
        """
        if not (0.0 <= amount <= 0.04):  # Maximum closing distance for Panda hand
            raise ValueError("PandaHand: Amount must be between 0.0 and 0.04 meters.")

        try:
            # Set joint targets for the hand
            joint_targets = {}
            for joint in self._joint_names:
                joint_targets[joint] = amount

            self._move_group.set_joint_value_target(joint_targets)

            # Plan and execute the movement
            rospy.loginfo(f"PandaHand: Moving hand to {amount} meters...")
            success = self._move_group.go(wait=True)

            # Ensure no residual motion
            self._move_group.stop()

            if not success:
                rospy.logwarn(f"PandaHand: Failed to move hand to {amount} meters.")
                return False
            
            rospy.loginfo(f"PandaHand: Successfully moved hand to {amount} meters.")
            return True

        except Exception as e:
            rospy.logerr(f"PandaHand: Exception occurred while moving hand to {amount} meters: {e}")
            return False



    def attach_hand(self, 
                    object_name):
        """
        Attaches an object to the hand so that it moves with the hand.
        
        :param object_name: The name of the object to attach (e.g., 'wp_bottom').
        :return: True if successful, False otherwise.
        """
        # Check if the object exists in the scene
        known_objects = self._scene.get_known_object_names()
        if object_name not in known_objects:
            rospy.logwarn(f"PandaHand: Object '{object_name}' not found in the scene. Cannot attach.")
            return False

        # Attach the object to the end effector
        self._scene.attach_box(self._panda_hand, object_name, touch_links=self._touch_links)

        # Validate that the mesh is attached
        attached_objects = self._scene.get_attached_objects([object_name])
        if object_name in attached_objects:
            rospy.loginfo(f"PandaHand: Attached object '{object_name}' to the group '{self._grasping_group}'.")
            return True
        else:
            rospy.logwarn(f"PandaHand: Failed to attach object '{object_name}' to the group '{self._grasping_group}'.")
            return False



    def detach_hand(self, 
                    object_name):
        """
        Detaches an object from the hand in the planning scene.

        :param object_name: The name of the object to detach (e.g., 'wp_bottom').
        :return: True if successful, False otherwise.
        """
        # Check if the object is currently attached
        attached_objects = self._scene.get_attached_objects([object_name])
        if object_name not in attached_objects:
            rospy.logwarn(f"PandaHand: Object '{object_name}' is not attached to the hand. Cannot detach.")
            return False

        # Detach the object from the end effector
        self._scene.remove_attached_object(self._panda_hand, name=object_name)

        # Validate that the object is detached
        attached_objects = self._scene.get_attached_objects([object_name])
        if object_name not in attached_objects:
            rospy.loginfo(f"PandaHand: Successfully detached object '{object_name}' from the group '{self._grasping_group}.")
            return True
        else:
            rospy.logwarn(f"PandaHand: Failed to detach object '{object_name}' from the group '{self._grasping_group}.")
            return False
    


    def attach_test(self, 
                    cube_name="test_cube", 
                    size=(0.075, 0.075, 0.075)):
        """
        A test function for spawning a cube in the Panda's open hand and attaches it to the 
        end-effector.

        :param cube_name: The name of the cube to spawn (default is "test_cube").
        :param size: The size of the cube as a tuple (x, y, z) in meters (default is 5cm cube).
        :return: True if the cube was successfully attached, False otherwise.
        """
        # makes sure grippers are open
        self.move_grippers(0.04)

        # Define the position for the cube to spawn (inside the open gripper)
        cube_pose = msg.PoseStamped()
        cube_pose.header.frame_id = self._panda_hand
        cube_pose.pose.position.z = 0.11  # A bit above the gripper
        cube_pose.pose.orientation.w = 1.0

        # Spawn the cube in the planning scene
        rospy.loginfo(f"PandaHand: Spawning cube '{cube_name}' with size {size} in the open hand.")
        self._scene.add_box(cube_name, cube_pose, size=size)

        known_objects = self._scene.get_known_object_names()
        if cube_name not in known_objects:
            rospy.logerr(f"PandaHand: Failed to spawn cube '{cube_name}' in the scene.")
            return False

        # Attach the cube to the robot
        self._scene.attach_box(self._panda_hand, cube_name, touch_links=self._touch_links)

        # Validate that the cube is attached
        attached_objects = self._scene.get_attached_objects([cube_name])
        if cube_name in attached_objects:
            rospy.loginfo(f"PandaHand: Successfully attached cube '{cube_name}' to the hand.")
            return True
        else:
            rospy.logwarn(f"PandaHand: Failed to attach cube '{cube_name}' to the hand.")
            return False