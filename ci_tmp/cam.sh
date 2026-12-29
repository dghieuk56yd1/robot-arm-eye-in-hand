#!/bin/bash
# does the camera driver (usb_cam) of the Pi read and decode a camera's JPEG pictures?
source scripts/_env.sh; ffmpeg -loglevel error -y -i /tmp/p.jpg -vf scale=640:480 -pix_fmt yuvj422p -q:v 4 /tmp/f.jpg
for caps in 0 1; do for how in ffmpeg python; do
  sudo modprobe -r v4l2loopback; sudo modprobe v4l2loopback video_nr=10 exclusive_caps=$caps; sleep 2; sudo chmod a+rw /dev/video10; echo "######## caps $caps, $how"
  if [ $how = ffmpeg ]; then ffmpeg -loglevel error -re -loop 1 -i /tmp/f.jpg -r 30 -c:v copy -f v4l2 /dev/video10 & else python3 ci_tmp/feed.py /dev/video10 /tmp/f.jpg & fi; F=$!; sleep 3
  kill -0 $F && echo "feeder runs"; timeout 6 v4l2-ctl -d /dev/video10 --stream-mmap --stream-count=60 2>&1 | tail -n 3 | cut -c1-200; echo
  (VIDEO=/dev/video10 timeout -s INT 9 ./scripts/camera.sh 2>&1 | while read -r l; do echo "$(date +%S.%N | cut -c1-5) $l"; done | tail -n 8) & sleep 4; timeout 4 ros2 topic hz /camera/image_raw/compressed 2>&1 | tail -n 2; wait %2 2>/dev/null; sleep 6; kill $F; wait $F 2>/dev/null
done; done; true
