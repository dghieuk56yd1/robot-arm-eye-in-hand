# shared: PORT = the way to the ESP32: its serial port if the USB cable is plugged in, else its address on WiFi.
#   PORT=/dev/ttyUSB1 ./scripts/...   this port (not used by another program)
#   WIFI=1 ./scripts/...              WiFi although the cable is plugged in
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
[ -d "${ROBOT_ROS:-$HOME/robot-ros}/envs/robot" ] && source "$ROOT/scripts/_env.sh"   # Raspberry Pi: python3 with all packages
leave_wifi() { :; }   # _wifi.sh and _hotspot.sh replace it
if [ -z "$PORT" ] && [ -z "$WIFI" ]; then
  # the ttyUSB number changes after a USB reconnect; the by-id name does not
  ids=(/dev/serial/by-id/*)
  if [ -e "${ids[0]}" ] && [ ${#ids[@]} -eq 1 ]; then
    PORT="$(readlink -f "${ids[0]}")"
  else
    ports=(/dev/ttyUSB* /dev/ttyACM*)
    ports=($(ls ${ports[@]} 2>/dev/null))
    if [ ${#ports[@]} -eq 1 ]; then PORT="${ports[0]}"
    elif [ ${#ports[@]} -gt 1 ]; then echo "!! several serial ports: ${ports[*]}  -> PORT=/dev/ttyUSBx $0"; exit 1
    elif [ -n "$NEED_USB" ]; then echo "!! no ESP32 serial port found: USB cable plugged in?"; exit 1
    fi
  fi
fi
if [ -z "$PORT" ] && [ -n "$PI" ]; then   # the Pi opens the WiFi, the ESP32 joins it
  source "$ROOT/scripts/_hotspot.sh"
  use_hotspot || exit 1
elif [ -z "$PORT" ]; then                 # the ESP32 opens the WiFi, the laptop joins it
  source "$ROOT/scripts/_wifi.sh"
fi
echo "ESP32 port: $PORT"
if [[ "$PORT" == /* ]] && command -v fuser >/dev/null && fuser "$PORT" >/dev/null 2>&1; then
  echo "!! $PORT is already open in another program (start.sh? arm_cli? Serial Monitor?): close it first"; exit 1
fi
