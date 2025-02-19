#!/usr/bin/env python3

# Copyright (C) 2025 Vincent Schmitt - All Rights Reserved
# You may use, distribute and modify this code under the
# terms of the Educational Community License (ECL), Version 2.0.
# 
# You should have received a copy of the ECL license with
# this file. If not, please write to: schmittv@hs-pforzheim.de,
# or visit: https://opensource.org/licenses/ECL-2.0

import rospy
import paho.mqtt.client as mqtt

class MQTTTConnector:
    def __init__(self):
        # Initialize the ROS node
        rospy.init_node("glueing_mqtt_connector", anonymous=True)

        # Load MQTT parameters from the ROS parameter server
        self.mqtt_broker = rospy.get_param("glueing/mqtt/mqtt_broker", "localhost")
        self.mqtt_port = rospy.get_param("glueing/mqtt/mqtt_port", 1883)
        self.mqtt_topic_speed = rospy.get_param("glueing/mqtt/topic/speed", "glueing/mqtt/topic/speed")
        self.mqtt_topic_wait = rospy.get_param("glueing/mqtt/topic/wait_time", "glueing/mqtt/topic/wait_time")

        # ROS parameter names for storing received values
        self.param_speed_factor = "glueing/speed"
        self.param_wait_time = "glueing/wait_time"

        # Set up MQTT client
        self.client = mqtt.Client()
        self.client.on_connect = self.on_connect
        self.client.on_message = self.on_message

        try:
            # Connect to the MQTT broker
            rospy.loginfo(f"MQTT Connector: Connecting to MQTT broker: {self.mqtt_broker}:{self.mqtt_port}")
            self.client.connect(self.mqtt_broker, self.mqtt_port, 60)
        except Exception as e:
            rospy.logerr(f"MQTT Connector: Failed to connect to MQTT broker: {e}")
            return

        # Start the MQTT loop in the background, terminates only when calling .disconnect()
        self.client.loop_start()



    def on_connect(self, client, userdata, flags, rc):
        """ Callback function triggered when connected to the MQTT broker. """
        if rc == 0:
            rospy.loginfo("MQTT Connector: Successfully connected to MQTT broker!")
            # Subscribe to relevant topics
            client.subscribe(self.mqtt_topic_speed)
            client.subscribe(self.mqtt_topic_wait)
        else:
            rospy.logerr(f"MQTT Connector: Failed to connect to MQTT broker, return code: {rc}")



    def on_message(self, client, userdata, msg):
        """ Handles incoming MQTT messages. Must be utf-8 floats of topics:
         * glueing/mqtt/topic/speed
         * glueing/mqtt/topic/wait_time
        """
        try:
            # TODO: check formatting
            value = float(msg.payload.decode("utf-8"))
            
            # speed 
            if msg.topic == self.mqtt_topic_speed:
                if 0.0 < value <= 1.0:
                    rospy.set_param(self.param_speed_factor, value)
                    rospy.loginfo(f"MQTT Connector: Updated speed factor parameter: {value}")
                    # Update the velocity scaling to the new factor, this triggers the updater
                    rospy.set_param("glueing/velocity_scaling", value)
                else:
                    rospy.logwarn(f"MQTT Connector: Recieved Value on glueing/mqtt/topic/speed is not between 0 and 1: {value}")
            # wait_time
            elif msg.topic == self.mqtt_topic_wait:
                rospy.set_param(self.param_wait_time, value)
                rospy.loginfo(f"MQTT Connector: Updated wait time parameter: {value} seconds")
        
        except ValueError as e:
            rospy.logwarn(f"MQTT Connector: Invalid value received for {msg.topic}: {msg.payload.decode('utf-8')}: {e}")



    def shutdown(self):
        """ Ensures a clean shutdown by stopping the MQTT connection. """
        rospy.loginfo("MQTT Connector: Shutting down MQTT node. Disconnecting from broker...")
        self.client.loop_stop()
        self.client.disconnect()



if __name__ == "__main__":
    try:
        node = MQTTTConnector()
        rospy.spin()  # Keeps the ROS node running until shutdown
    except rospy.ROSInterruptException:
        pass