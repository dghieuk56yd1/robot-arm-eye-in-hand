#!/bin/bash
# Real arm over USB.   ./scripts/robot_real.sh            (finds the ESP32 port by itself)
#                      PORT=/dev/ttyUSB1 ./scripts/robot_real.sh
source "$(dirname "$0")/_env.sh"
source "$(dirname "$0")/_port.sh"
ros2 launch arm_bringup robot.launch.py serial_port:="$PORT"
