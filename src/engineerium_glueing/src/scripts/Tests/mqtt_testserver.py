#!/usr/bin/env python3

# Copyright (C) 2025 Vincent Schmitt - All Rights Reserved
# You may use, distribute and modify this code under the
# terms of the Educational Community License (ECL), Version 2.0.
# 
# You should have received a copy of the ECL license with
# this file. If not, please write to: schmittv@hs-pforzheim.de,
# or visit: https://opensource.org/licenses/ECL-2.0

import paho.mqtt.client as mqtt
import time
import random

def print_green(text):
    print(f"\033[92mTestserver: {text}\033[0m")  # ANSI-Code for green

# MQTT Broker settings
MQTT_BROKER = "localhost"
MQTT_PORT = 1883
MQTT_TOPIC_SPEED = "glueing/mqtt/topic/speed"
MQTT_TOPIC_WAIT = "glueing/mqtt/topic/wait_time"

# Create an MQTT client instance
client = mqtt.Client()

def on_connect(client, userdata, flags, rc):
    """ Callback function triggered when the client connects to the broker. """
    if rc == 0:
        print_green("Successfully connected to MQTT broker.")
    else:
        print_green(f"Connection failed with return code: {rc}")

# Assign the callback function for connection
client.on_connect = on_connect

try:
    print_green(f"Connecting to MQTT broker: {MQTT_BROKER}:{MQTT_PORT}")
    client.connect(MQTT_BROKER, MQTT_PORT, 60)
    client.loop_start()  # Start the MQTT loop in the background
except Exception as e:
    print_green(f"Error: Could not connect to MQTT broker: {e}")
    exit(1)

# Cyclically publish test data
try:
    while True:
        # Simulated random speed factor can be bewtween 0..1
        speed = round(random.uniform(0.1, 0.75), 2)       

        # Simulated random wait time (s) must be > 0
        wait_time = round(random.uniform(40.0, 70.0), 2)

        # Publish MQTT messages
        client.publish(MQTT_TOPIC_SPEED, str(speed))
        print_green(f"Published speed factor: {speed}")

        client.publish(MQTT_TOPIC_WAIT, str(wait_time))
        print_green(f"Published wait time: {wait_time} s")

        time.sleep(30)  # Wait 30 seconds before sending the next message

except KeyboardInterrupt:
    client.loop_stop()
    client.disconnect()
    print_green("MQTT server loging off.")
