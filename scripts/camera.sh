#!/bin/bash
# Wrist USB camera -> /camera/image_raw, /camera/camera_info.
# Override:  VIDEO=/dev/video2 ./scripts/camera.sh
# Format:    default MJPEG 30 Hz; old raw mode:  PIX=yuyv2rgb FPS=25 ./scripts/camera.sh
source "$(dirname "$0")/_env.sh"
# Only one instance (two nodes publishing the same topics look like ID jumps / crashes)
exec 9>/tmp/arm_camera.lock
flock -n 9 || { echo "!! camera is already running in another terminal: stop it (Ctrl+C) first"; exit 1; }
source "$(dirname "$0")/_video.sh"
if command -v v4l2-ctl >/dev/null; then
  # Still slow in the dark? fixed exposure, e.g.  EXPOSURE=150 ./scripts/camera.sh
  # (units of 100 us -> 150 = 15 ms; lower = darker but always full fps)
  if [ -n "$EXPOSURE" ]; then
    v4l2-ctl -d "$VIDEO" -c auto_exposure=1 -c exposure_time_absolute="$EXPOSURE" 2>/dev/null \
      || v4l2-ctl -d "$VIDEO" -c exposure_auto=1 -c exposure_absolute="$EXPOSURE" 2>/dev/null
  fi
  echo "exposure: $(v4l2-ctl -d "$VIDEO" --list-ctrls 2>/dev/null | grep -E 'auto_exposure|exposure_auto |exposure_time_absolute|exposure_absolute|dynamic_framerate|auto_priority' | awk '{print $1"="$NF}' | tr '\n' ' ')"
fi
ros2 run usb_cam usb_cam_node_exe --ros-args -r __node:=wrist_camera \
  --params-file "$REPO/ros2_ws/src/arm_bringup/config/camera.yaml" -p video_device:="$VIDEO" \
  -p pixel_format:="${PIX:-mjpeg2rgb}" -p framerate:="${FPS:-30.0}" \
  -r image_raw:=/camera/image_raw -r camera_info:=/camera/camera_info \
  -r image_raw/compressed:=/camera/image_raw/compressed \
  -r image_raw/compressedDepth:=/camera/image_raw/compressedDepth \
  -r image_raw/theora:=/camera/image_raw/theora
