#!/bin/bash
# the real start.sh with a camera made of a still picture
/tmp/esp32 -addr 0.0.0.0 -events /tmp/ev & E=$!
[ -e /dev/video10 ] || { echo 'no video device: still picture as a ROS program'; printf '%s\n' '#!/bin/bash' 'source "$(dirname "$0")/_env.sh"' "exec python3 $PWD/ci_tmp/fakecam.py /tmp/p.jpg" > scripts/camera.sh; }
ffmpeg -loglevel error -re -loop 1 -i /tmp/p.jpg -vf scale=640:480 -r 30 -c:v mjpeg -q:v 4 -pix_fmt yuvj422p -f v4l2 /dev/video10 & F=$!; sleep 5
mkfifo /tmp/keys; (sleep 1; for i in $(seq 200); do grep -q "sẵn sàng" /tmp/out && break; sleep 1; done; (timeout 25 ./scripts/check.sh > /tmp/check 2>&1); top -b -d 5 -n 2 -w 200 | awk '/^top/ {k++} k == 2' | head -24 > /tmp/top; echo 1; sleep 12;  echo 4; sleep 16) > /tmp/keys &
export DISPLAY= VIDEO=/dev/video10; timeout 260 ./scripts/start.sh < /tmp/keys > /tmp/out 2>&1; echo "start.sh ended with $?"; cat /tmp/out; echo ----; cat /tmp/check; echo ----; cat /tmp/top; tail -n 12 logs/vision.log; tail -n 5 logs/camera.log; kill $E $F 2>/dev/null; true
