#!/usr/bin/env python3

# Copyright (C) 2025 Vincent Schmitt - All Rights Reserved
# You may use, distribute, and modify this code under the
# terms of the Educational Community License (ECL), Version 2.0.
# 
# You should have received a copy of the ECL license with
# this file. If not, please write to: schmittv@hs-pforzheim.de,
# or visit: https://opensource.org/licenses/ECL-2.0

import rospy
import signal
import functools
from std_msgs.msg import String

class GlueingUpdater:
    # Static Variables
    shutdown_requested = False

    def __init__(self):
        # Member
        self._last_velocity_scaling = None
        self._last_acceleration_scaling = None

        # register signal handler
        signal.signal(signal.SIGINT, self.signal_handler)



    def signal_handler(self, 
                       sig, 
                       frame):
        """ Signal handler for Ctrl+C (SIGINT) """
        rospy.logwarn("Updater: Shutdown signal received!")
        GlueingUpdater.shutdown_requested = True



    def update_scaling_factors(self, 
                               move_group,
                               velocity_scaling,
                               acceleration_scaling):
        """ Update the scaling factors velocity and acceleration """
        move_group.set_max_velocity_scaling_factor(velocity_scaling)
        move_group.set_max_acceleration_scaling_factor(acceleration_scaling)
        rospy.loginfo(f"Updater: Updated scaling: velocity={velocity_scaling}, acceleration={acceleration_scaling}")



    def check_params_callback(self, 
                              event, 
                              move_group):
        """ Callback function to check for parameter changes """
        current_velocity_scaling = rospy.get_param("glueing/velocity_scaling", None)
        current_acceleration_scaling = rospy.get_param("glueing/acceleration_scaling", None)

        # Check if the parameters have changed
        if current_velocity_scaling != self._last_velocity_scaling or \
           current_acceleration_scaling != self._last_acceleration_scaling:

            # Call the function to update scaling factors
            self.update_scaling_factors(move_group, current_velocity_scaling, current_acceleration_scaling)

            # Store the new values for the next check
            self._last_velocity_scaling = current_velocity_scaling
            self._last_acceleration_scaling = current_acceleration_scaling



    @staticmethod
    def auto_shutdown_check(func):
        """ Decorator, checks for shutdown after each intensive action (planning, moving of the robot).
        For more information, see: https://de.wikipedia.org/wiki/Decorator """
        @functools.wraps(func)
        def wrapper(*args, **kwargs):
            # First, call the original function
            result = func(*args, **kwargs)

            # Then, check for shutdown
            if GlueingUpdater.shutdown_requested or rospy.is_shutdown():
                raise rospy.ROSInterruptException("Shutdown detected.")

            return result
        return wrapper



class StatusUpdater:
    def __init__(self):
        # Publisher for status updates
        self.status_pub = rospy.Publisher('/glueing/status', String, queue_size=10)



    def update_status(self, status):
        """
        Publish a status update to the /glueing_status topic.
        :param status: String describing the current status.
        """
        rospy.loginfo(f"Updater: Status Update: {status}")
        self.status_pub.publish(status)