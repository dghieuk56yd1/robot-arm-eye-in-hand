#!/bin/bash
# Fake hardware (no ESP32).   ./scripts/robot_mock.sh
source "$(dirname "$0")/_env.sh"
ros2 launch arm_bringup robot.launch.py use_mock_hardware:=true
