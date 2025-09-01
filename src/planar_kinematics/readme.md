# Planar 3-Link Manipulator – ROS 2 Package

This package implements forward and inverse kinematics for a planar 3-DOF manipulator.  
Developed in VM UTM - Linux Ubuntu 24.04 (since my computer is a mac)
## Dependencies

Make sure ROS 2 Jazzy is installed:  

sudo apt update && sudo apt upgrade -y
sudo apt install ros-jazzy-desktop python3-colcon-common-extensions -y

Source ROS 2 in every new terminal:  

source /opt/ros/jazzy/setup.bash

## Build Instructions

1. Clone into a workspace:  
```
mkdir -p ~/ros2_ws/src
cd ~/ros2_ws/src
git clone https://github.com/agadhitya/ROS2_3_link_planar_kinematics.git
```

2. Build the workspace:  
```
cd ~/ros2_ws
colcon build --packages-select planar_kinematics --cmake-clean-cache
```
3. Source the workspace:  

`source install/setup.bash`

## Run the Demo

The package provides a **launch file** that starts:  
- forward_kinematics_node: publishes the end-effector pose given θ1, θ2, θ3  
- inverse_kinematics_node: subscribes to the pose and computes θ1, θ2, θ3 back  

Run with:  

```
ros2 launch planar_kinematics kinematics_launch.py theta1:=0.1 theta2:=0.1 theta3:=0.3
```
