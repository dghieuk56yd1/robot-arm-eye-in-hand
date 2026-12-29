#!/bin/bash
# the real start.sh with a virtual USB camera and a virtual screen
gcc -shared -fPIC -o /tmp/shim.so ci_tmp/shim.c; sed -i 's#^ros2 run usb_cam#LD_PRELOAD=/tmp/shim.so ros2 run usb_cam#' scripts/camera.sh
/tmp/esp32 -addr 0.0.0.0 -events /tmp/ev & E=$!
Xvfb :9 -screen 0 1280x800x24 > /dev/null 2>&1 & X=$!
ffmpeg -loglevel error -re -loop 1 -i /tmp/p.jpg -vf scale=640:480 -r 30 -c:v mjpeg -q:v 4 -pix_fmt yuvj422p -f v4l2 /dev/video10 & F=$!; sleep 5
mkfifo /tmp/keys; (sleep 1; for i in $(seq 200); do grep -q "sẵn sàng" /tmp/out && break; sleep 1; done; sleep 4; (source scripts/_env.sh; for t in /camera/image_raw/compressed /vision/debug_image/compressed; do echo "$t"; timeout 7 ros2 topic hz $t 2>&1 | grep -A1 average | tail -n 2; done > /tmp/check); DISPLAY=:9 import -window root /tmp/screen.png; free -m > /tmp/top; top -b -d 5 -n 2 -w 160 | awk '/^top/ {k++} k == 2' | head -20 >> /tmp/top; echo 3; sleep 9; echo 4; sleep 16) > /tmp/keys &
export DISPLAY=:9 VIDEO=/dev/video10; timeout 200 ./scripts/start.sh < /tmp/keys > /tmp/out 2>&1; echo "start.sh ended with $?"; cat /tmp/out; echo ----; cat /tmp/check; echo ----; cat /tmp/top; echo ----; tail -n 12 logs/vision.log; echo ----; tail -n 8 logs/camera.log; echo ----; tail -n 5 logs/view.log; kill $E $F $X 2>/dev/null; convert /tmp/screen.png -trim -resize 900x -quality 45 /tmp/s.jpg; echo SHOT; base64 -w 180 /tmp/s.jpg; echo TOHS; true
