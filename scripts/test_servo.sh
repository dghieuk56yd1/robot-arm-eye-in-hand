#!/bin/bash
# Tay bị giật: do servo, dây, nguồn hay do phần camera? Thử từng servo trong 2 phút (tắt start.sh trước).   ./scripts/test_servo.sh
source "$(dirname "$0")/_port.sh"
exec python3 "$(dirname "$0")/../tools/test_servo.py" "$PORT"
