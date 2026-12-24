#!/bin/bash
# Real arm over USB.   ./scripts/robot_real.sh            (finds the ESP32 port by itself)
#                      PORT=/dev/ttyUSB1 ./scripts/robot_real.sh
source "$(dirname "$0")/_env.sh"
if [ -z "$PORT" ]; then
  # the ttyUSB number changes after a USB reconnect; the by-id name does not
  ids=(/dev/serial/by-id/*)
  if [ -e "${ids[0]}" ] && [ ${#ids[@]} -eq 1 ]; then
    PORT="$(readlink -f "${ids[0]}")"
  else
    ports=(/dev/ttyUSB* /dev/ttyACM*)
    ports=($(ls ${ports[@]} 2>/dev/null))
    if [ ${#ports[@]} -eq 1 ]; then PORT="${ports[0]}"
    elif [ ${#ports[@]} -eq 0 ]; then echo "!! no ESP32 serial port found: USB cable plugged in?"; exit 1
    else echo "!! several serial ports: ${ports[*]}  -> PORT=/dev/ttyUSBx ./scripts/robot_real.sh"; exit 1
    fi
  fi
fi
echo "ESP32 port: $PORT"
if command -v fuser >/dev/null && fuser "$PORT" >/dev/null 2>&1; then
  echo "!! $PORT is already open in another program (arm_cli? another robot_real.sh?): close it first"; exit 1
fi
ros2 launch arm_bringup robot.launch.py serial_port:="$PORT"
