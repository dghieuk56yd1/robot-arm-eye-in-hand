#!/bin/bash
# Train YOLO bằng ảnh trong dataset/, so sánh với model gốc, lưu arm_objects.pt:   ./scripts/train.sh
# Model nhẹ cho Raspberry Pi (arm_objects_pi.pt), train trên laptop:  PI=1 ./scripts/train.sh
# Hết bộ nhớ card:  BATCH=4 ./scripts/train.sh
cd "$(dirname "${BASH_SOURCE[0]}")/.." && exec python3 tools/train.py --batch "${BATCH:-8}" \
  ${PI:+--model yolov8n.pt --imgsz 416 --epochs 80 --out arm_objects_pi.pt} "$@"
