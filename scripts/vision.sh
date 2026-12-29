#!/bin/bash
# YOLO + ByteTrack on the camera image (needs camera.sh). View: ./scripts/view_camera.sh yolo
source "$(dirname "$0")/_env.sh"
# Only one instance (two nodes publishing the same topics look like ID jumps / crashes)
exec 9>/tmp/arm_vision.lock
flock -n 9 || { echo "!! vision is already running in another terminal: stop it (Ctrl+C) first"; exit 1; }
# Faster, less accurate model:  MODEL=yolov8n.pt ./scripts/vision.sh
# Model trained on our own objects (tools/train.py), if there is one
opts=()
if [ -n "$PI" ]; then   # Raspberry Pi: without outlines of the bottle (no wrist roll), and the programs that steer the arm go first (nice)
  opts=(-p "axis_model:=''")
  # the light model made for it with  PI=1 ./scripts/train.sh  on the laptop
  [ -z "$MODEL" ] && [ -f "$REPO/arm_objects_pi.pt" ] && MODEL="$REPO/arm_objects_pi.pt" && opts+=(-p imgsz:=416)
fi
[ -z "$MODEL" ] && [ -f "$REPO/arm_objects.pt" ] && MODEL="$REPO/arm_objects.pt"
[ "$1" = --convert ] && opts+=(-p convert_only:=true)   # install_pi.sh: only prepare the model
${PI:+nice -n 5} ros2 run arm_vision yolo_tracker --ros-args --params-file "$REPO/ros2_ws/src/arm_vision/config/vision.yaml" \
  ${MODEL:+-p "model:=$MODEL"} "${opts[@]}"
