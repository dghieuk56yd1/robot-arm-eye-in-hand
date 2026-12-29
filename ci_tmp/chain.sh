#!/bin/bash
# the whole chain in real time against the program of the ESP32
export REPO_=$PWD W=/tmp/run_pi NVS=/tmp/nvs RTC=/tmp/rtc; mkdir -p $W; source scripts/_env.sh; export PORT=192.168.4.1
/tmp/esp32 -addr 0.0.0.0 -monitor 5005 -events $W/events & sleep 5.2; go() { local n=$1; shift; setsid "$@" > $W/$n.log 2>&1 < /dev/null & P+=($!); }
go robot ./scripts/robot_real.sh; for i in $(seq 160); do grep -qE "activated.*gripper_controller" $W/robot.log && break; sleep .25; done
go moveit ./scripts/moveit.sh; for i in $(seq 160); do grep -q "You can start planning now" $W/moveit.log && break; sleep .25; done
export CAMFPS=${CAMFPS:-5.5} PICDELAY=${PICDELAY:-.16} PICJITTER=.03; go world python3 ci_tmp/world.py $W/world camera_optical_frame tool0; sleep 2; date +%s.%N > $W/t0; go ibvs ./scripts/ibvs.sh; sleep 45; uptime | sed 's/.*load/load/' > $W/load
for p in "${P[@]}"; do kill -INT -- -$p; done; sleep 3; for p in "${P[@]}"; do kill -KILL -- -$p; done 2>/dev/null; kill $(jobs -p) 2>/dev/null
python3 ci_tmp/phases.py pi; grep -h "KẾT LUẬN\|Độ trễ" $W/ibvs.log; tail -n 3 $W/robot.log $W/moveit.log $W/world.log | cut -c1-200
