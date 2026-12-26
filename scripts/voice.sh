#!/bin/bash
# Ra lệnh bằng giọng nói (hoặc gõ câu lệnh rồi Enter). Bình thường chạy từ ./scripts/start.sh, phím 5.
#   chọn micro khác (xem tên bằng: arecord -L):  MIC=plughw:1,0 ./scripts/voice.sh
source "$(dirname "$0")/_env.sh"
exec ros2 run arm_voice voice --ros-args -p "model:=$REPO/voice_model" ${MIC:+-p "mic:=$MIC"}
