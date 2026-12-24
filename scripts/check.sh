#!/bin/bash
# Quick health check: middleware, topics, image rate.   ./scripts/check.sh
source "$(dirname "$0")/_env.sh"
echo "RMW_IMPLEMENTATION=${RMW_IMPLEMENTATION:-<default FastDDS>}"
echo "--- topics ---"; ros2 topic list
echo "--- /camera/image_raw/compressed rate (5 s) ---"; timeout 5 ros2 topic hz /camera/image_raw/compressed
