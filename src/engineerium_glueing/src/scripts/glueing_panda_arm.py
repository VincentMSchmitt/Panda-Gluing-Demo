#!/usr/bin/env python3

# Copyright (C) 2024 Vincent Schmitt - All Rights Reserved
# You may use, distribute and modify this code under the
# terms of the Educational Community License (ECL), Version 2.0.
# 
# You should have received a copy of the ECL license with
# this file. If not, please write to: schmittv@hs-pforzheim.de,
# or visit: https://opensource.org/licenses/ECL-2.0

from math import pi, radians
import rospy
from geometry_msgs import msg
from sensor_msgs.msg import JointState
from moveit_msgs.msg import RobotState
import tf.transformations as tf

from glueing_updater import GlueingUpdater

class PandaArm(object):
    def __init__(self, move_group, robot, scene):
        super(PandaArm, self).__init__()
        
        # Class members
        self._box_name = ""
        self._robot = robot
        self._scene = scene
        self._move_group = move_group
        self._planning_frame = move_group.get_planning_frame()
        self._eef_link = move_group.get_end_effector_link()
        self._group_names = robot.get_group_names()
        self._joint_names = self._move_group.get_active_joints()

        # Log
        rospy.loginfo("PandaArm: Planning frame: {}".format(self._planning_frame))
        rospy.loginfo("PandaArm: End effector link: {}" .format(self._eef_link))
        rospy.loginfo("PandaArm: Available Planning Groups: {}".format(self._group_names))
        rospy.loginfo("PandaArm: Joint Names: {}".format(self._joint_names))



    @GlueingUpdater.auto_shutdown_check
    def plan_path(self, 
                  position=(0,0,0), 
                  orientation=tf.quaternion_from_euler(0,pi,pi/4), 
                  start_joint_values=None):
        """
        This function plans a movement towards a defined position. If a start configuration in Form
        of joint values is given, the planing will happen from that configuration as starting 
        point. If no configuration is given, the function will use the current configuration.
        
        :param position: The position, that the robot will move to (x,y,z)
        :param z_offset: The orientation the robot will try to achive: Euler(x,y,z) or Quaternion(x,y,z,w). Default: (0,pi,pi/4)
        :param start_joint_values: The joint values to start the plan from. If not provided, the current joint values will be used.
        :return: Planned path and the final pose after the plan.
        """
                
        # Use the provided start_joint_values or get the current joint values
        if start_joint_values is None:
            start_joint_values = self._move_group.get_current_joint_values()

        # Create Pose message for the target position
        target_pose = msg.Pose()
        target_pose.position = msg.Point(*position)

        # save current states of the joints defined above
        current_joint_state = JointState()
        current_joint_state.name = self._joint_names
        current_joint_state.position = start_joint_values

        # set the start state with the current joint values
        moveit_robot_state = RobotState()
        moveit_robot_state.joint_state = current_joint_state
        self._move_group.set_start_state(moveit_robot_state)    # Start State

        # Convert orientation tuple to geometry_msgs/Quaternion
        if isinstance(orientation, (tuple, list)):
            if len(orientation) == 3:
                # If orientation is a (x, y, z) tuple (Euler), convert to quaternion
                q = tf.quaternion_from_euler(*orientation)
                target_pose.orientation = msg.Quaternion(*q)
            elif len(orientation) == 4:
                # If orientation is already a (x, y, z, w) tuple (Quaternion), just assign
                target_pose.orientation = msg.Quaternion(*orientation)
            else:
                rospy.logwarn("PandaArm: Invalid orientation tuple length.")
                return None
        else:
            rospy.logwarn("PandaArm: Invalid orientation format provided. Expected tuple or list.")
            return None

        # Plan to the defined pose
        self._move_group.set_pose_target(target_pose)           # Goal State
        plan = self._move_group.plan()
        
        # It is always good to clear the targets after planning with poses
        self._move_group.clear_pose_targets()

        # if planning fails, raise exeption
        if not plan[0]:
            exception_str = """
                PandaArm: Trajectory could not be planned for a destination of {} with starting joint angles {}.
                Please make sure target and destination are reachable by the robot.
            """.format(target_pose, start_joint_values)
            raise Exception(exception_str)

        # Returning the planned movement and the planed joint values
        previous_ending_joint_angles = plan[1].joint_trajectory.points[-1].positions
        return plan[1], previous_ending_joint_angles



    @GlueingUpdater.auto_shutdown_check
    def move_to_pose():
        raise NotImplementedError



    @GlueingUpdater.auto_shutdown_check
    def move_to_object(self, mesh_name, 
                   x_offset=0.0, 
                   y_offset=0.0, 
                   z_offset=0.0, 
                   rotation_deg=45.0, 
                   start_joint_values=None):
        """
        Plans and executes a movement towards a mesh object. If a start configuration in form
        of joint values is given, the planning will happen from that configuration as the starting 
        point. If no configuration is given, the function will use the current configuration.

        :param mesh_name: Name of the mesh object to move towards as string.
        :param x_offset: Offset to be added to the mesh's x-coordinate (default 0.0).
        :param y_offset: Offset to be added to the mesh's y-coordinate (default 0.0).
        :param z_offset: Offset to be added to the mesh's z-coordinate (default 0.0).
        :param rotation_deg: Rotation around the z-axis in degrees (default 45 deg).
        :param start_joint_values: The joint values to start the plan from. If not provided, the current joint values will be used.
        :return: True if execution succeeded, False otherwise.
        """
        # Retrieve position of the mesh
        object_poses = self._scene.get_object_poses([mesh_name])

        # mesh not found
        if mesh_name not in object_poses:
            rospy.logwarn(f"PandaArm: Could not retrieve pose for {mesh_name}.")
            return False

        mesh_pose = object_poses[mesh_name]
        rospy.loginfo(f"PandaArm: Position of {mesh_name}: ({mesh_pose.position.x}, {mesh_pose.position.y}, {mesh_pose.position.z})")

        # Adjust position for planning with offsets
        new_position = (
            mesh_pose.position.x + x_offset,
            mesh_pose.position.y + y_offset,
            mesh_pose.position.z + z_offset
        )

        rotation_rad = radians(rotation_deg)

        # Fixed downward orientation quaternion
        downward_orientation = tf.quaternion_from_euler(0, pi, 0)

        # Rotation around Z-axis
        z_rotation = tf.quaternion_from_euler(0, 0, rotation_rad)

        # Combine downward orientation with Z-axis rotation
        final_orientation = tf.quaternion_multiply(z_rotation, downward_orientation)

        # Convert final_orientation to a Python tuple
        final_orientation = tuple(final_orientation)

        # Plan to the new position and adjusted orientation using the joint values from the previous plan
        try:
            plan, _ = self.plan_path(position=new_position, orientation=final_orientation, 
                                     start_joint_values=start_joint_values)
            # plan failed
            if not plan:
                rospy.logwarn("PandaArm: Planning failed.")
                return False
            
            rospy.loginfo(f"PandaArm: Successfully planned to {mesh_name}. Executing the plan...")
            success = self._move_group.execute(plan, wait=True)
            self._move_group.stop()                 # Ensure no residual motion
            self._move_group.clear_pose_targets()   # Clear pose targets
            
            # execution failed
            if not success:
                rospy.logwarn("PandaArm: Execution failed.")
                return False
            
            rospy.loginfo("PandaArm: Execution succeeded.")
            return True

        except Exception as e:
            rospy.logerr(f"PandaArm: Exception during planning or execution: {e}")
            return False



    @GlueingUpdater.auto_shutdown_check
    def move_to_named_target(self, target_name, start_joint_values=None):
        """
        Moves directly to a named target defined in the MoveIt configuration.
        
        :param target_name: The name of the target pose (e.g., "ready").
        :param start_joint_values: The joint values to start the move from. If not provided, the current joint values will be used.
        :return: True if execution succeeded, False otherwise.
        """
        try:
            # Use the provided start_joint_values or get the current joint values
            if start_joint_values is None:
                start_joint_values = self._move_group.get_current_joint_values()

            # Save the current joint state
            current_joint_state = JointState()
            current_joint_state.name = self._joint_names
            current_joint_state.position = start_joint_values

            # Set the start state with the given joint values
            moveit_robot_state = RobotState()
            moveit_robot_state.joint_state = current_joint_state
            self._move_group.set_start_state(moveit_robot_state)

            # Set the named target
            self._move_group.set_named_target(target_name)

            # Plan and execute to the target
            rospy.loginfo(f"PandaArm: Moving to the named target '{target_name}'...")
            success = self._move_group.go(wait=True)
            self._move_group.stop()                 # Ensure no residual motion
            self._move_group.clear_pose_targets()   # Clear pose targets

            if success:
                rospy.loginfo(f"PandaArm: Successfully moved to the named target '{target_name}'.")
                return True
            else:
                rospy.logwarn(f"PandaArm: Failed to move to the named target '{target_name}'.")
                return False
        except Exception as e:
            rospy.logerr(f"PandaArm: Exception occurred while moving to the named target '{target_name}': {e}")
            return False



    def move_linear_x(self, distance, step_size=0.01):
        """
        Moves the robot linearly in the x-axis.

        :param distance: Distance to move in meters (positive or negative).
        :param step_size: Resolution of the path (default: 0.01 m).
        :param jump_threshold: Jump threshold for avoiding large joint jumps.
        :return: True if the motion succeeded, False otherwise.
        """
        return self._move_linear_cartesian([distance, 0, 0], step_size)



    def move_linear_y(self, distance, step_size=0.01):
        """
        Moves the robot linearly in the y-axis.

        :param distance: Distance to move in meters (positive or negative).
        :param step_size: Resolution of the path (default: 0.01 m).
        :param jump_threshold: Jump threshold for avoiding large joint jumps.
        :return: True if the motion succeeded, False otherwise.
        """
        return self._move_linear_cartesian([0, distance, 0], step_size)



    def move_linear_z(self, distance, step_size=0.01):
        """
        Moves the robot linearly in the z-axis.

        :param distance: Distance to move in meters (positive or negative).
        :param step_size: Resolution of the path (default: 0.01 m).
        :param jump_threshold: Jump threshold for avoiding large joint jumps.
        :return: True if the motion succeeded, False otherwise.
        """
        return self._move_linear_cartesian([0, 0, distance], step_size)



    def _scale_plan_speed(self, plan):
        """
        Scales the velocity and acceleration of a given trajectory plan.

        :param plan: The planned trajectory.
        :return: The modified plan with adjusted speed and acceleration.
        """
        # Gets the params from the param server (if param not set, uses given argument as value)
        # For security reason, the fallback values are low
        velocity_scaling = rospy.get_param("glueing/velocity_scaling", 0.1)
        acceleration_scaling = rospy.get_param("glueing/acceleration_scaling", 0.05)

        # if velocity_scaling is 0, we need to set it to a low value instead, to prevent div by 0
        velocity_scaling = max(velocity_scaling, 1e-6)

        for point in plan.joint_trajectory.points:
            point.time_from_start = rospy.Duration(point.time_from_start.to_sec() / velocity_scaling)

            if point.velocities:
                point.velocities = [v * velocity_scaling for v in point.velocities]

            if point.accelerations:
                point.accelerations = [a * acceleration_scaling for a in point.accelerations]

        return plan



    @GlueingUpdater.auto_shutdown_check
    def _move_linear_cartesian(self, delta, step_size=0.01):
        """
        Helper function to perform Cartesian path planning for linear movement.

        :param delta: A list [dx, dy, dz] specifying the movement in meters along each axis.
        :param step_size: Resolution of the path (default: 0.01 m).
        :param jump_threshold: Jump threshold for avoiding large joint jumps.
        :param avoid_collisions: Whether to avoid collisions during the path (default: True).
        :return: True if the motion succeeded, False otherwise.
        """
        waypoints = []

        # Force an update of the robot's current state
        self._move_group.set_start_state_to_current_state()

        # Get the current pose of the end effector
        target_pose = self._move_group.get_current_pose().pose
        target_pose.position.x += delta[0]
        target_pose.position.y += delta[1]
        target_pose.position.z += delta[2]

        waypoints.append(target_pose)

        # Compute the Cartesian path
        rospy.loginfo(f"PandaArm: Planning Cartesian path with delta: {delta}")
        try:
            (plan, fraction) = self._move_group.compute_cartesian_path(
                waypoints,
                step_size
            )
        except Exception as e:
            rospy.logerr(f"PandaArm: Error during Cartesian path computation: {e}")
            return False

        # Check if the path was successfully planned
        if fraction < 1.0:
            rospy.logwarn(f"PandaArm: Could not compute a complete Cartesian path. Fraction achieved: {fraction}")
            return False

        # Scale velocity
        plan = self._scale_plan_speed(plan)

        # Execute the plan
        success = self._move_group.execute(plan, wait=True)
        self._move_group.stop()                 # Ensure no residual motion
        self._move_group.clear_pose_targets()   # Clear pose targets

        if not success:
            rospy.logerr("PandaArm: Error while executing Cartesian path.")
        
        rospy.loginfo("PandaArm: Cartesian path executed.")
        return success