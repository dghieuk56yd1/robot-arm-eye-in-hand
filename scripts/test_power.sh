#!/bin/bash
# Nguồn 5 V có đủ khỏe không? Chạy 1, 3 rồi 5 servo cùng lúc để đo V-G (tắt start.sh trước).   ./scripts/test_power.sh
source "$(dirname "$0")/_port.sh"
exec python3 "$(dirname "$0")/../tools/test_power.py" "$PORT"
