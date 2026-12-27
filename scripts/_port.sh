# shared: PORT = serial port of the ESP32 (unless given: PORT=/dev/ttyUSB1 ./scripts/...), not used by another program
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
    else echo "!! several serial ports: ${ports[*]}  -> PORT=/dev/ttyUSBx $0"; exit 1
    fi
  fi
fi
echo "ESP32 port: $PORT"
if command -v fuser >/dev/null && fuser "$PORT" >/dev/null 2>&1; then
  echo "!! $PORT is already open in another program (start.sh? arm_cli? Serial Monitor?): close it first"; exit 1
fi
