#!/bin/bash
# IBVS state machine (needs robot_real.sh + moveit.sh + camera.sh + vision.sh).
#   ALIGN only (safe first test):  ALIGN_ONLY=1 ./scripts/ibvs.sh
#   whole sequence, gripper never closes (until it is calibrated):  NO_GRIP=1 ./scripts/ibvs.sh
#   gripper stops higher / lower above the table (m):  MIN_Z=0.025 ./scripts/ibvs.sh
#   move the grasp point (m, seen from the base; negative = forward / left):  BACK=0.03 RIGHT=0.01 ./scripts/ibvs.sh
#   closing angle for this object in degrees, as found with "6 <deg>" in arm_cli:  GRIP=50 ./scripts/ibvs.sh
#   speed of aligning / going down (default 3.5, calmer 2):  SPEED=2 ./scripts/ibvs.sh
#   never turn the wrist (joint4):  WRIST=0 ./scripts/ibvs.sh
#   stay down after REACH (10 min, Ctrl+C to end) to look and measure:  HOLD=1 NO_GRIP=1 ./scripts/ibvs.sh
#   wait for commands on /arm/command (voice) instead of picking by itself:  COMMAND=1 ./scripts/ibvs.sh
source "$(dirname "$0")/_env.sh"
extra=()
over=()   # settings given here win over the per-object table in ibvs.yaml
num() { LC_ALL=C printf "%.4f" "$1"; }   # ROS wants a decimal number: 0 -> 0.0000
[ -n "$ALIGN_ONLY" ] && extra=(-p align_cycles:=1000000)
[ -n "$NO_GRIP" ] && over+=(grip) && extra+=(-p gripper_closed:=0.0)
[ -n "$GRIP" ] && over+=(grip) && extra+=(-p "gripper_closed:=$(awk -v d="$GRIP" 'BEGIN{printf "%.4f", d*3.14159265/180}')")
[ "$WRIST" = 0 ] && extra+=(-p use_wrist_roll:=false)
[ -n "$SPEED" ] && extra+=(-p "jog_scale:=$(num "$SPEED")")
[ -n "$MIN_Z" ] && over+=(min_z) && extra+=(-p "min_tool_z:=$(num "$MIN_Z")")
[ -n "$BACK" ] && over+=(back) && extra+=(-p "grasp_back:=$(num "$BACK")")
[ -n "$RIGHT" ] && over+=(right) && extra+=(-p "grasp_right:=$(num "$RIGHT")")
[ -n "$COMMAND" ] && extra+=(-p wait_command:=true)
[ -n "$HOLD" ] && extra+=(-p gripper_wait:=600.0)
[ ${#over[@]} -gt 0 ] && extra+=(-p "overrides:=[$(IFS=,; echo "${over[*]}")]")
ros2 run arm_ibvs ibvs_node --ros-args --params-file "$REPO/ros2_ws/src/arm_ibvs/config/ibvs.yaml" "${extra[@]}"
