#!/bin/bash
# MoveIt + MoveIt Servo + RViz (start robot_mock.sh or robot_real.sh first).
# On a Raspberry Pi without RViz, it would take the time that YOLO needs:   RVIZ=1 ./scripts/moveit.sh   shows it there too.
source "$(dirname "$0")/_env.sh"
ros2 launch arm_moveit_config moveit.launch.py ${PI:+rviz:=$([ -n "$RVIZ" ] && echo true || echo false)}
