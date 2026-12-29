#!/bin/bash
# Nạp firmware cho ESP32 (tắt start.sh trước).   ./scripts/flash.sh
NEED_USB=1 WIFI=
source "$(dirname "$0")/_port.sh"
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
PIO=(python3 -m platformio)
if ! python3 -c "import platformio" 2>/dev/null; then
  PIO=("$HOME/.platformio/penv/bin/platformio")      # bản cài theo PlatformIO trong VS Code
  [ -x "${PIO[0]}" ] || { echo "!! Chưa có PlatformIO, chạy: python3 -m pip install --user platformio"; exit 1; }
fi
read -r -p "Đỡ tay robot, tắt nguồn 5 V, giữ cáp USB. Xong thì bấm Enter: "
"${PIO[@]}" run -d "$REPO/firmware/esp32_arm_controller" -e esp32dev -t upload --upload-port "$PORT" &&
  echo "Nạp xong. Đỡ tay rồi bật lại nguồn 5 V: tay chạy về tư thế lần cuối (thường là tư thế tìm vật), kẹp mở."
