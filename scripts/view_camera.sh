#!/bin/bash
# Show an image topic (JPEG streams, light over DDS).
#   ./scripts/view_camera.sh            -> camera
#   ./scripts/view_camera.sh yolo       -> YOLO boxes
source "$(dirname "$0")/_env.sh"
case "$1" in
  ""|camera) t=/camera/image_raw/compressed ;;
  yolo|/vision/debug_image) t=/vision/debug_image/compressed ;;
  *) t="$1" ;;
esac
ros2 run rqt_image_view rqt_image_view "$t"
