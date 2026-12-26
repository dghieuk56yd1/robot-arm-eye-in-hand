#!/bin/bash
# YOLO + ByteTrack on the camera image (needs camera.sh). View: ./scripts/view_camera.sh yolo
source "$(dirname "$0")/_env.sh"
# Only one instance (two nodes publishing the same topics look like ID jumps / crashes)
exec 9>/tmp/arm_vision.lock
flock -n 9 || { echo "!! vision is already running in another terminal: stop it (Ctrl+C) first"; exit 1; }
# Faster, less accurate model:  MODEL=yolov8n.pt ./scripts/vision.sh
# Model trained on our own objects (tools/train.py), if there is one
[ -z "$MODEL" ] && [ -f "$REPO/arm_objects.pt" ] && MODEL="$REPO/arm_objects.pt"
ros2 run arm_vision yolo_tracker --ros-args --params-file "$REPO/ros2_ws/src/arm_vision/config/vision.yaml" \
  ${MODEL:+-p "model:=$MODEL"}
