#!/bin/bash
# Print HC-SR04 distance published by the hardware interface (needs robot_real.sh).
source "$(dirname "$0")/_env.sh"
ros2 topic echo /ultrasonic/range --field range
