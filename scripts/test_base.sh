#!/bin/bash
# Đế quay thật nhanh bao nhiêu, có bị kẹt hay sụt áp không? Đo bằng camera trong 2 phút rồi ghi vào ibvs.yaml (tắt start.sh trước).   ./scripts/test_base.sh
source "$(dirname "$0")/_port.sh"
source "$(dirname "$0")/_video.sh"
exec python3 "$(dirname "$0")/../tools/test_base.py" "$PORT" "$VIDEO"
