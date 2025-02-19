#!/usr/bin/env python3

# Copyright (C) 2024 Vincent Schmitt - All Rights Reserved
# You may use, distribute and modify this code under the
# terms of the Educational Community License (ECL), Version 2.0.
# 
# You should have received a copy of the ECL license with
# this file. If not, please write to: schmittv@hs-pforzheim.de,
# or visit: https://opensource.org/licenses/ECL-2.0

import rospy
import os
import rospy
import rospkg
from geometry_msgs import msg
import tf.transformations as tf

class MeshSpawner(object):
    def __init__(self, scene, clear_scene=True):
        super(MeshSpawner, self).__init__()

        # Members
        self._box_name = ""
        self._scene = scene
        self._mesh_positions = {}

        if clear_scene:
            self.remove_all_objects()



    def get_mesh_position(self, 
                          name):
        """
        Returns the position and orientation of a mesh in the scene. If the object was not added by 
        this class, it queries the scene for the position.

        :param name: The name of the mesh object.
        :return: Tuple of position and orientation, or None if not found.
        """
        if name in self._mesh_positions:
            return self._mesh_positions.get(name, None)
        
        # Query the scene for the position of known objects
        known_objects = self._scene.get_known_object_names()
        if name in known_objects:
            object_poses = self._scene.get_object_poses([name])
            if name in object_poses:
                pose = object_poses[name]
                position = (pose.position.x, pose.position.y, pose.position.z)
                orientation = (pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w)
                return position, orientation
        
        rospy.logerr(f"MeshSpawner: Object '{name}' not found in the scene.")
        return None



    def spawn_model(self, 
                    part_path, 
                    position=(0,0,0), 
                    orientation=(0.0, 0.0, 0.0), 
                    scale=(1,1,1)):
        """
        Spawns a mesh at a defined position, with a defined orientation. It extracts the name of 
        the CAD model from the path and uses it as the name for the imported model.

        :param part_path: The local path to the mesh (in the package).
        :param position: A tuple, that definies the position of the spawned model (x, y, z).
        :param orientation: A tupel, that definies the orientierung of the spawned modell (x, y, z, w).
        :param scale: The scale override of the spawned model (x, y, z).
        :returns: the found mesh_name
        """

        # extract the name of the file
        base_name = os.path.basename(part_path)
        mesh_name = os.path.splitext(base_name)[0]

        # Check if the object already exists in the scene
        known_objects = self._scene.get_known_object_names()
        if mesh_name in known_objects:
            rospy.logwarn(f"MeshSpawner: Object '{mesh_name}' already exists in the scene. Skipping spawn.")
            return mesh_name

        # Convert orientation tuple to geometry_msgs/Quaternion
        if isinstance(orientation, (tuple, list)):
            if len(orientation) == 3:
                # If orientation is a (x, y, z) tuvelocity_scalingple (Euler), convert to quaternion
                q = tf.quaternion_from_euler(*orientation)
                orientation = msg.Quaternion(*q)
            elif len(orientation) == 4:
                # If orientation is already a (x, y, z, w) tuple (Quaternion), just assign
                orientation = msg.Quaternion(*orientation)
            else:
                rospy.logwarn("MeshSpawner: Invalid orientation tuple length.")
                return None
        else:
            rospy.logwarn("MeshSpawner: Invalid orientation format provided. Expected tuple or list.")
            return None

        # define the position/orientation
        mesh_pose = msg.PoseStamped()
        mesh_pose.header.frame_id = "world"
        mesh_pose.pose.position = msg.Point(*position)
        mesh_pose.pose.orientation = orientation

        # build the path
        package_path = rospkg.RosPack().get_path('engineerium_glueing')
        mesh_path = os.path.join(package_path, part_path)

        # add the mesh
        self._scene.add_mesh(mesh_name, mesh_pose, mesh_path, size=(scale[0],scale[1],scale[2]))
        self._mesh_positions[mesh_name] = (position, orientation)
        rospy.loginfo("MeshSpawner: Spawned {}".format(mesh_name))

        return mesh_name
    


    def remove_model(self, mesh_name):
        """
        Removes a mesh object from the scene.

        :param mesh_name: The name of the mesh object to remove.
        :return: True if the object was successfully removed, False otherwise.
        """
        # Check if the object exists in the scene
        known_objects = self._scene.get_known_object_names()
        if mesh_name not in known_objects:
            rospy.logwarn(f"MeshSpawner: Object '{mesh_name}' not found in the scene. Cannot remove.")
            return False

        # Remove the object from the scene
        self._scene.remove_world_object(mesh_name)

        # Validate that the object is removed
        known_objects_after_removal = self._scene.get_known_object_names()
        if mesh_name not in known_objects_after_removal:
            rospy.loginfo(f"MeshSpawner: Object '{mesh_name}' successfully removed from the scene.")
            return True
        else:
            rospy.logwarn(f"MeshSpawner: Failed to remove object '{mesh_name}' from the scene.")
            return False



    def detach_all(self):
        """
        Detaches all objects currently attached to the robot in the planning scene.

        :return: True if all objects were successfully detached, False otherwise.
        """
        try:
            # Get all attached objects in the planning scene
            attached_objects = self._scene.get_attached_objects()
            
            if not attached_objects:
                return True

            # Detach each object
            for object_name in attached_objects.keys():
                self._scene.remove_attached_object(name=object_name)
                rospy.loginfo(f"MeshSpawner: Detached object '{object_name}' from the robot.")

            # Validate that all objects are detached
            detached_objects = self._scene.get_attached_objects()
            if not detached_objects:
                return True
            else:
                rospy.logwarn("MeshSpawner: Some objects could not be detached.")
                return False

        except Exception as e:
            rospy.logerr(f"MeshSpawner: Exception occurred while detaching objects: {e}")
            return False



    def remove_all_objects(self):
        """
        Removes all objects from the scene, regardless of who created them.
        """
        self.detach_all()

        # Get all known objects in the scene
        known_objects = self._scene.get_known_object_names()

        # Log the objects to be removed
        rospy.loginfo(f"MeshSpawner: Removing all objects. Known objects: {known_objects}")

        # Remove each object
        for obj_name in known_objects:
            self._scene.remove_world_object(obj_name)
            rospy.loginfo(f"MeshSpawner: Removed object '{obj_name}' from the scene.")

        # Clear the local mesh position dictionary, as it is no longer valid
        self._mesh_positions.clear()
        rospy.loginfo("MeshSpawner: All objects removed from the scene.")