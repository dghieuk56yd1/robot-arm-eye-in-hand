#!/bin/bash
# Quick health check: middleware, topics, image rate, delay.   ./scripts/check.sh   (while start.sh runs)
source "$(dirname "$0")/_env.sh"
echo "RMW_IMPLEMENTATION=${RMW_IMPLEMENTATION:-<default FastDDS>}"
echo "--- topics ---"; ros2 topic list
echo "--- /camera/image_raw/compressed rate (5 s) ---"; timeout 5 ros2 topic hz /camera/image_raw/compressed
# delay = now - header.stamp, the time at which the camera took the picture
echo "--- delay in s: picture taken -> in the computer (5 s) ---"; timeout 5 ros2 topic delay /camera/image_raw/compressed
echo "--- delay in s: picture taken -> YOLO done (5 s, object in view) ---"; timeout 5 ros2 topic delay /vision/target
