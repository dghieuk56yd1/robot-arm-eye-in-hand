#!/bin/bash
# pictures per second of YOLO and processor time with different thread settings
sed -i 's#^ros2 run usb_cam#LD_PRELOAD=/tmp/shim.so ros2 run usb_cam#' scripts/camera.sh; gcc -shared -fPIC -o /tmp/shim.so ci_tmp/shim.c; source scripts/_env.sh; export VIDEO=/dev/video10
ffmpeg -loglevel error -re -loop 1 -i /tmp/p.jpg -vf scale=640:480 -r 30 -c:v mjpeg -q:v 4 -pix_fmt yuvj422p -f v4l2 /dev/video10 & sleep 3
try() { # name, camera settings, vision settings
  echo "######## $1"; env $2 setsid ./scripts/camera.sh > /tmp/c.log 2>&1 & local c=$!; env $3 setsid ./scripts/vision.sh > /tmp/v.log 2>&1 & local v=$!
  for i in $(seq 40); do grep -q "ready" /tmp/v.log && break; sleep 1; done; sleep 2
  timeout 9 ros2 topic hz /vision/debug_image/compressed 2>&1 | grep average | tail -n 1; grep -h "per picture" /tmp/v.log | cut -c40-
  top -b -d 4 -n 2 -w 160 | awk '/^top/ {k++} k == 2' | grep -E "Cpu|usb_cam|yolo"
  [ "$1" = A ] && top -H -b -d 3 -n 2 -w 160 | awk '/^top/ {k++} k == 2' | sed -n 7,24p
  [ "$1" = A ] && { p=$(pgrep -f usb_cam_node_exe | tail -n 1); grep -oE "/[^ ]*(omp|tbb|jpeg|blas|avcodec)[^ ]*" /proc/$p/maps | sort -u; p=$(pgrep -f yolo_tracker | tail -n 1); echo --; grep -oE "/[^ ]*(omp|tbb|blas|ncnn)[^ ]*" /proc/$p/maps | sort -u; }
  kill -INT -- -$c -$v; sleep 3; kill -KILL -- -$c -$v 2>/dev/null; }
P="OMP_WAIT_POLICY=PASSIVE KMP_BLOCKTIME=0"
try A X=1 X=1
try "B passive" "$P" "$P"
try "C camera with one thread" "OMP_NUM_THREADS=1" X=1
try "D camera one, vision passive" "OMP_NUM_THREADS=1" "$P"
try "E camera one, vision 3" "OMP_NUM_THREADS=1" "OMP_NUM_THREADS=3"
try "F camera one, 15 pictures" "OMP_NUM_THREADS=1 FPS=15.0" "$P"
true
