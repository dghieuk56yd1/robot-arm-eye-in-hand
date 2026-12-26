#!/bin/bash
# Train YOLO bằng ảnh trong dataset/, so sánh với model gốc, lưu arm_objects.pt:   ./scripts/train.sh
# Hết bộ nhớ card:  BATCH=4 ./scripts/train.sh
cd "$(dirname "${BASH_SOURCE[0]}")/.." && exec python3 tools/train.py --batch "${BATCH:-8}" "$@"
