#!/bin/bash
# Camera intrinsics with the printed checkerboard (9x7 squares = 8x6 inner corners, 25 mm).
# Move the board around until X, Y, Size, Skew bars are green -> CALIBRATE -> SAVE -> COMMIT.
# Result: /tmp/calibrationdata.tar.gz (ost.yaml inside) -> copy to ros2_ws/src/arm_bringup/config/wrist_camera.yaml
source "$(dirname "$0")/_env.sh"
# The gripper hides part of the image, so coverage is uneven: keep the principal point at the
# image centre, fx = fy and no tangential distortion -> a stable result from fewer samples.
# Full free calibration instead:  FREE=1 ./scripts/calib_camera.sh
opts=(--fix-principal-point --fix-aspect-ratio --zero-tangent-dist)
[ -n "$FREE" ] && opts=()
ros2 run camera_calibration cameracalibrator --size 8x6 --square 0.025 "${opts[@]}" \
  --ros-args -r image:=/camera/image_raw -p camera:=/camera
