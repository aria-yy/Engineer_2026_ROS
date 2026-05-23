#! /bin/bash

source /opt/ros/humble/setup.bash

cd /home/hanjiang/Servo_control
# Source the ROS 2 workspace setup script
source install/setup.bash

# Run the custom controller node
ros2 launch hj_arm_control servo_demo.launch.py