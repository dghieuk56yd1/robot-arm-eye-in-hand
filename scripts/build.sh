#!/bin/bash
# Install missing ROS deps and build the workspace.   ./scripts/build.sh
source "$(dirname "$0")/_env.sh"
cd "$REPO/ros2_ws"
[ -n "$PI" ] || rosdep install --from-paths src --ignore-src -y --rosdistro humble
colcon build --symlink-install
