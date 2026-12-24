#!/bin/bash
# Keyboard jog through MoveIt Servo (needs robot + moveit running).
source "$(dirname "$0")/_env.sh"
ros2 run arm_ibvs arm_teleop
