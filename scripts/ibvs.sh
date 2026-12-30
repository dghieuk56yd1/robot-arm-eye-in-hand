#!/bin/bash
# IBVS state machine (needs robot_real.sh + moveit.sh + camera.sh + vision.sh).
#   ALIGN only (safe first test):  ALIGN_ONLY=1 ./scripts/ibvs.sh
#   whole sequence, gripper never closes (until it is calibrated):  NO_GRIP=1 ./scripts/ibvs.sh
#   gripper stops higher / lower above the table (m):  MIN_Z=0.025 ./scripts/ibvs.sh
#   move the grasp point (m, seen from the base; negative = forward / left):  BACK=0.03 RIGHT=0.01 ./scripts/ibvs.sh
#   closing angle for this object in degrees, as found with "6 <deg>" in arm_cli:  GRIP=50 ./scripts/ibvs.sh
#   calmer aligning / going down / following (default 1 = fastest):  SPEED=0.6 ./scripts/ibvs.sh
#   never turn the wrist (joint4):  WRIST=0 ./scripts/ibvs.sh
#   stay down after REACH (10 min, Ctrl+C to end) to look and measure:  HOLD=1 NO_GRIP=1 ./scripts/ibvs.sh
#   object on the table instead of in the air (camera looks down):  AIR=0 ./scripts/ibvs.sh
#   object in the air: grasp higher (m; negative = lower):  UP=0.01 ./scripts/ibvs.sh
#   only follow the object, e.g. held in a hand, never grasp:  FOLLOW=1 ./scripts/ibvs.sh
#   without the two neural networks (Kalman filter looks ahead, fuzzy rules choose the gain):  AI=0 FOLLOW=1 ./scripts/ibvs.sh
source "$(dirname "$0")/_env.sh"
extra=()
over=()   # settings given here win over the per-object table in ibvs.yaml
num() { LC_ALL=C printf "%.4f" "$1"; }   # ROS wants a decimal number: 0 -> 0.0000
[ -n "$ALIGN_ONLY" ] && extra=(-p align_cycles:=1000000)
[ -n "$NO_GRIP" ] && over+=(grip) && extra+=(-p gripper_closed:=0.0)
[ -n "$GRIP" ] && over+=(grip) && extra+=(-p "gripper_closed:=$(awk -v d="$GRIP" 'BEGIN{printf "%.4f", d*3.14159265/180}')")
[ "$WRIST" = 0 ] && extra+=(-p use_wrist_roll:=false)
[ -n "$SPEED" ] && extra+=(-p "speed:=$(num "$SPEED")")
[ -n "$MIN_Z" ] && over+=(min_z) && extra+=(-p "min_tool_z:=$(num "$MIN_Z")")
[ -n "$BACK" ] && over+=(back) && extra+=(-p "grasp_back:=$(num "$BACK")")
[ -n "$RIGHT" ] && over+=(right) && extra+=(-p "grasp_right:=$(num "$RIGHT")")
if [ -n "$FOLLOW" ]; then      # the movement is written down, tools/train_predictor.py learns from it
  mkdir -p "$REPO/logs"
  extra+=(-p follow:=true -p "track_log:=$REPO/logs/track_$(date +%m%d_%H%M%S).csv")
fi
[ "$AIR" = 0 ] && extra+=(-p air:=false)
[ -n "$UP" ] && extra+=(-p "air_up:=$(num "$UP")")
[ "$AI" = 0 ] && extra+=(-p predictor:=none -p gain_net:=none)
[ -n "$HOLD" ] && extra+=(-p gripper_wait:=600.0)
[ ${#over[@]} -gt 0 ] && extra+=(-p "overrides:=[$(IFS=,; echo "${over[*]}")]")
ros2 run arm_ibvs ibvs_node --ros-args --params-file "$REPO/ros2_ws/src/arm_ibvs/config/ibvs.yaml" "${extra[@]}"
