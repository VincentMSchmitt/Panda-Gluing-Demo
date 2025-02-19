#!/usr/bin/env python3

# Copyright (C) 2025 Vincent Schmitt - All Rights Reserved
# You may use, distribute, and modify this code under the
# terms of the Educational Community License (ECL), Version 2.0.
# 
# You should have received a copy of the ECL license with
# this file. If not, please write to: schmittv@hs-pforzheim.de,
# or visit: https://opensource.org/licenses/ECL-2.0

import rospy
from math import pi

from glueing_updater import GlueingUpdater, StatusUpdater
from glueing_timer import GlueingTimer

@GlueingUpdater.auto_shutdown_check
def spawn_objects(ms):
    """ 
    Spawns all the meshes needed for the glueing process.
    
    :returns: Scene-Objects of the meshes.
    """
    objects = {
        "wp_storage_bottom": ms.spawn_model("src/CollisionObjects/storage_workpiece_bottom.dae", position=(0.5,-0.25,0)),
        "wp_bottom": ms.spawn_model("src/CollisionObjects/workpiece_bottom.dae", position=(0.5,-0.25,0), orientation=(0,0,pi)),
        "wp_storage_top": ms.spawn_model("src/CollisionObjects/storage_workpiece_top.dae", position=(0.5,0.25,0)),
        "wp_top": ms.spawn_model("src/CollisionObjects/workpiece_top.dae", position=(0.5,0.25,0)),
        "wp_storage_nozzle": ms.spawn_model("src/CollisionObjects/storage_nozzle.dae", position=(0.0,-0.5,0.085)),
        "nozzle": ms.spawn_model("src/CollisionObjects/nozzle.dae", position=(0,-0.5,0.085)),
        "mounting_plate": ms.spawn_model("src/CollisionObjects/mounting_plate.dae", position=(0.5,0,0.005)),
    }
    rospy.loginfo("Glueing: Spawning models completed.")
    return objects



@GlueingUpdater.auto_shutdown_check
def assamble(panda_arm,
             panda_hand,
             ms,
             scene,
             wp_storage_bottom,
             wp_bottom,
             wp_storage_top,
             wp_top,
             wp_storage_nozzle,
             nozzle,
             mounting_plate):
    """
    The entrie assamble process in 8 Steps is definied in this function. These are: 
    1. Grabbing wp_bottom
    2. Adding wp_bottom to the mounting plate
    3. Grabbing the nozzle
    4. Glueing
    5. Dropping of the nozzle
    6. Grabbing wp_top
    7. Adding wp_top to wp_bottom
    8. Moving to the "ready" position

    :param panda_arm: An instance of the PandaArm Class, used for controling the arm.
    :param panda_hand: An instance of the PandaHand Class, used for controling the hand.
    :param ms: An instance of the MeshSpawner Class, used for spawning and removing meshes in the scene.
    :param scene: The planing scene Interface. If this object is not given to the function, planing to saved goals fails.
    :param wp_storage_bottom: The scene object of the storage from wp_bottom.
    :param wp_bottom: The scene object of wp_bottom.
    :param wp_top: The scene object of wp_top.
    :param wp_storage_top: The scene object of the storage from wp_top.
    :param wp_storage_nozzle: The scene object of the storage of the nozzle.
    :param nozzle: The scene object of the nozzle.
    :param mounting_plate: The scene object of the mounting plate.
    """
    rospy.logwarn("Glueing: Starting assembly process...")
    status_updater = StatusUpdater()

    try:
        # Step 0: Ensure the movement starts in the ready position
        status_updater.update_status("Assambly: Step 0 - Ready Position")
        panda_arm.move_to_named_target("ready")

        # Step 1: Grab wp_bottom
        status_updater.update_status("Assambly: Step 1 - Grab wp_bottom")
        panda_hand.move_grippers(0.04)
        panda_arm.move_to_object(wp_storage_bottom, z_offset=0.25, rotation_deg=45.0)
        panda_arm.move_to_object(wp_bottom, z_offset=0.1425, rotation_deg=45.0)
        panda_hand.attach_hand(wp_bottom)
        panda_hand.move_grippers(0.02)
        ms.remove_model(wp_storage_bottom)
        panda_arm.move_linear_z(0.1)
        wp_storage_bottom = ms.spawn_model('src/CollisionObjects/storage_workpiece_bottom.dae',
                                           position=(0.5,-0.25,0), orientation=(0,0,0))

        # Step 2: Add wp_bottom to the mounting_plate
        status_updater.update_status("Assambly: Step 2 - Add wp_bottom to the mounting_plate")
        panda_arm.move_to_object(mounting_plate, x_offset=0.1, z_offset=0.1425, rotation_deg=45.0)
        panda_hand.detach_hand(wp_bottom)
        ms.remove_model(wp_bottom)
        panda_arm.move_linear_x(-0.1)
        panda_hand.move_grippers(0.04)
        wp_bottom = ms.spawn_model('src/CollisionObjects/workpiece_bottom.dae', 
                            position=(0.5,0.0,0.005), orientation=(0,0,pi))
        panda_arm.move_linear_z(0.1)

        # Step 3: Grab the nozzle
        # TODO: This throws an planing and execution error with a minimal goal error (-1e6)
        status_updater.update_status("Assambly: Step 3 - Grab the nozzle")
        panda_arm.move_to_object(nozzle, z_offset=0.25, rotation_deg=45.0)
        panda_arm.move_linear_z(-0.105)
        panda_hand.attach_hand(nozzle)
        panda_hand.move_grippers(0.015)
        ms.remove_model(wp_storage_nozzle)
        panda_arm.move_linear_z(0.1)
        wp_storage_nozzle = ms.spawn_model('src/CollisionObjects/storage_nozzle.dae',
                                           position=(0.0,-0.5,0.085))

        # Step 4: Glue
        status_updater.update_status("Assambly: Step 4 - Glue")
        panda_arm.move_to_object(mounting_plate, y_offset=-0.04, z_offset=0.25, rotation_deg=45.0)
        # Save old vel
        old_vel = rospy.get_param("glueing/velocity_scaling", None) 
        rospy.set_param("glueing/velocity_scaling", 0.1) # the glueing has a fixed speed
        panda_arm.move_linear_y(0.08)
        # Reset to old vel
        if old_vel != None:
            rospy.set_param("glueing/velocity_scaling", old_vel)
        else:
            raise rospy.ROSInternalException("Value Error while trying to resetting velocity.")
        panda_arm.move_linear_z(0.1)
        glue_process_timer = GlueingTimer()
        glue_process_timer.start_timer() # Init timer

        # Step 5: Drop off the nozzle
        # TODO: This throws an planing and execution error with a minimal goal error (-1e6)
        status_updater.update_status("Assambly: Step 5 - Drop off the nozzle")
        panda_arm.move_to_object(wp_storage_nozzle, z_offset=0.25, rotation_deg=45.0)
        ms.remove_model(wp_storage_nozzle)
        panda_arm.move_linear_z(-0.1)
        wp_storage_nozzle = ms.spawn_model('src/CollisionObjects/storage_nozzle.dae', 
                                           position=(0.0,-0.5,0.085))
        panda_hand.move_grippers(0.04)
        panda_hand.detach_hand(nozzle)
        panda_arm.move_linear_z(0.1)

        # Step 6: Grab wp_top
        status_updater.update_status("Assambly: Step 6 - Grab wp_top")
        panda_arm.move_to_object(wp_top, z_offset=0.25, rotation_deg=45.0)
        panda_arm.move_linear_z(-0.065)
        panda_hand.attach_hand(wp_top)
        panda_hand.move_grippers(0.01)
        ms.remove_model(wp_storage_top)
        panda_arm.move_linear_z(0.1)
        wp_storage_top = ms.spawn_model('src/CollisionObjects/storage_workpiece_top.dae', 
                                        position=(0.5,0.25,0))

        # Step 7: Add wp_top to wp_bottom
        status_updater.update_status("Assambly: Step 7 - Add wp_top to wp_bottom")
        panda_arm.move_to_object(wp_bottom, z_offset=0.25, rotation_deg=45.0)
        glue_process_timer.wait_for_timer() # Wait for the timer (param wait_time param must be exhausted)
        panda_hand.detach_hand(wp_top)
        ms.remove_model(wp_top)
        panda_arm.move_linear_z(-0.07)
        panda_hand.move_grippers(0.04)
        wp_top = ms.spawn_model('src/CollisionObjects/workpiece_top.dae', 
                                position=(0.5,0.0,0.005), orientation=(0,0,pi))
        panda_arm.move_linear_z(0.1)

        # Step 8: Move back to the ready position
        status_updater.update_status("Assambly: Step 8 - Move back to the ready position")
        panda_arm.move_to_named_target("ready")

        rospy.loginfo("Glueing: Assembly finished.")

    except rospy.ROSInterruptException:
        rospy.loginfo("Glueing: Assembly interrupted by shutdown request.")



@GlueingUpdater.auto_shutdown_check
def disassamble(panda_arm,
                panda_hand,
                ms,
                scene,
                wp_storage_bottom,
                wp_bottom,
                wp_storage_top, 
                wp_top,
                wp_storage_nozzle,
                nozzle,
                mounting_plate):
    """
    The entrie disassamble process in 5 Steps is definied in this function. These are: 
    1. Removing wp_top from wp_bottom
    2. Dropping off wp_top at wp_storage_top
    3. Sliding off wp_bottom from the mounting plate
    4. Dropping off wp_bottom at wp_storage_bottom
    5. Moving back to the "ready" position

    :param panda_arm: An instance of the PandaArm Class, used for controling the arm.
    :param panda_hand: An instance of the PandaHand Class, used for controling the hand.
    :param ms: An instance of the MeshSpawner Class, used for spawning and removing meshes in the scene.
    :param scene: The planing scene Interface. If this object is not given to the function, planing to saved goals fails.
    :param wp_storage_bottom: The scene object of the storage from wp_bottom.
    :param wp_bottom: The scene object of wp_bottom.
    :param wp_top: The scene object of wp_top.
    :param wp_storage_top: The scene object of the storage from wp_top.
    :param wp_storage_nozzle: The scene object of the storage of the nozzle.
    :param nozzle: The scene object of the nozzle.
    :param mounting_plate: The scene object of the mounting plate.
    """
    rospy.logwarn("Glueing: Starting disassembly process...")
    status_updater = StatusUpdater()

    try:
        # Step 1: Remove wp_top from wp_bottom
        status_updater.update_status("Disassambly: Step 1 - Remove wp_top from wp_bottom")
        panda_arm.move_to_object(wp_top, z_offset=0.25, rotation_deg=45.0)
        panda_arm.move_linear_z(-0.065)
        panda_hand.attach_hand(wp_top)
        panda_hand.move_grippers(0.01)
        ms.remove_model(wp_bottom)
        panda_arm.move_linear_z(0.1)
        wp_bottom = ms.spawn_model('src/CollisionObjects/workpiece_bottom.dae', 
                                   position=(0.5,0.0,0.005), orientation=(0,0,pi))

        # Step 2: Drop off wp_top at wp_storage_top
        status_updater.update_status("Disassambly: Step 2 - Drop off wp_top at wp_storage_top")
        panda_arm.move_to_object(wp_storage_top, z_offset=0.25, rotation_deg=45.0)
        ms.remove_model(wp_storage_top)
        panda_arm.move_linear_z(-0.065)
        panda_hand.move_grippers(0.04)
        panda_hand.detach_hand(wp_top)
        wp_storage_top = ms.spawn_model('src/CollisionObjects/storage_workpiece_top.dae', 
                                        position=(0.5,0.25,0))
        panda_arm.move_linear_z(0.1)

        # Step 3: Slide off wp_bottom from mounting_plate
        status_updater.update_status("Disassambly: Step 3 - Slide off wp_bottom from mounting_plate")
        panda_arm.move_to_object(mounting_plate, z_offset=0.1425, rotation_deg=45.0)
        panda_hand.attach_hand(wp_bottom)
        panda_hand.move_grippers(0.02)
        ms.remove_model(mounting_plate)
        panda_arm.move_linear_x(-0.1)
        mounting_plate = ms.spawn_model('src/CollisionObjects/mounting_plate.dae', 
                                        position=(0.5,0,0.005))
        panda_arm.move_linear_z(0.1)

        # Step 4: Move wp_bottom to wp_storage_bottom
        status_updater.update_status("Disassambly: Step 4 - Move wp_bottom to wp_storage_bottom")
        panda_arm.move_to_object(wp_storage_bottom, z_offset=0.25, rotation_deg=45.0)
        ms.remove_model(wp_storage_bottom)
        panda_arm.move_linear_z(-0.1)
        wp_storage_bottom = ms.spawn_model('src/CollisionObjects/storage_workpiece_bottom.dae', 
                                        position=(0.5,-0.25,0), 
                                        orientation=(0,0,0))
        panda_hand.move_grippers(0.04)
        panda_hand.detach_hand(wp_bottom)
        panda_arm.move_linear_z(0.1)

        # Step 5: Move back to the home position
        status_updater.update_status("Disassambly: Step 5 - Move back to the home position")
        panda_arm.move_to_named_target("ready")

        rospy.loginfo("Glueing: Disassembly finished.")

    except rospy.ROSInterruptException:
        rospy.loginfo("Glueing: Disassembly interrupted by shutdown request.")
