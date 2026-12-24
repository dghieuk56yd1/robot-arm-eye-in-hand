#!/bin/bash
# Nạp firmware cho ESP32.   ./scripts/flash.sh
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
python3 -m platformio run -d "$REPO/firmware/esp32_arm_controller" -e esp32dev -t upload ${PORT:+--upload-port "$PORT"}
