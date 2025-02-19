# Engineerium Glueing Process

---

## 1. Installation (Ubuntu 20.04)

##### Step 1: Setup
```Bash
sudo apt-get install ros-noetic-rqt-joint-trajectory-controller
```

##### Step 2. MQTT:
Installing dependencies:
```Bash
pip install paho-mqtt
```

Installing the broker:
```Bash
sudo apt update
sudo apt install mosquitto mosquitto-clients
```

---

## 2. Launching 

##### Step 0: Start the broker (if it is not allready started):
```Bash
mosquitto -v
```

##### Step 1: Use launchfile for spawning panda in an gazebo world (ros_franka must be installed) 
Install like described here: --> https://frankaemika.github.io/docs/installation_linux.html
```Bash
roslaunch panda_moveit_config demo_gazebo.launch
```

##### Step 2: Use launchfile for the engineerium_glueing package
```Bash
roslaunch engineerium_glueing glueing.launch
```
This will start the following programms:
* `glueing_mqtt_connector.py` --> ROS-Node
* `glueing.py` --> ROS-Node

---

## 3. Other
##### This causes a bug somehow...
```Bash
rosparam get /effort_joint_trajectory_controller
```

##### Get the current process status
```Bash
rostopic echo /glueing/status
```

##### For Tests only: Only Spawn the Objects in RViz
```Bash
rosrun engineerium_tutorial_glueing spawn_objects.py
```

##### For Tests only: A local MQTT-Server for testing
If no MQTT-Server is available, a local server can be used for testing:
```Bash
roslaunch engineerium_glueing glueing.launch testing:=true
```

---




