#!/bin/bash
# MoveIt + MoveIt Servo + RViz (start robot_mock.sh or robot_real.sh first).
source "$(dirname "$0")/_env.sh"
ros2 launch arm_moveit_config moveit.launch.py
