#!/bin/bash
# Real arm.   ./scripts/robot_real.sh            (finds the ESP32 by itself: USB cable, without one WiFi)
#             PORT=/dev/ttyUSB1 ./scripts/robot_real.sh
source "$(dirname "$0")/_env.sh"
source "$(dirname "$0")/_port.sh"
ros2 launch arm_bringup robot.launch.py serial_port:="$PORT"
