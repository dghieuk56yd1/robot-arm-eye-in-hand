#!/bin/bash
# After pressing SAVE in the calibrator: install the result as wrist_camera.yaml.
source "$(dirname "$0")/_env.sh"
set -e
tmp=$(mktemp -d); tar -xzf /tmp/calibrationdata.tar.gz -C "$tmp" ost.yaml
sed -i 's/^camera_name: .*/camera_name: wrist_camera/' "$tmp/ost.yaml"
cp "$tmp/ost.yaml" "$REPO/ros2_ws/src/arm_bringup/config/wrist_camera.yaml"
echo "saved -> ros2_ws/src/arm_bringup/config/wrist_camera.yaml"; cat "$REPO/ros2_ws/src/arm_bringup/config/wrist_camera.yaml"
