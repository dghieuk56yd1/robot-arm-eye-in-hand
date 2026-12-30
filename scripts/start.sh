#!/bin/bash
# Chạy toàn bộ hệ thống trong một cửa sổ:   ./scripts/start.sh
# ESP32 cắm cáp USB thì chạy bằng dây, không cắm thì chạy bằng WiFi. Có cắm mà vẫn muốn WiFi: WIFI=1 ./scripts/start.sh
# Log của từng phần nằm trong thư mục logs/.
cd "$(dirname "${BASH_SOURCE[0]}")/.." || exit 1
mkdir -p logs
source scripts/_port.sh   # PORT = cổng USB hoặc địa chỉ WiFi của ESP32
export PORT
case "$PORT" in /*) LINK="cáp USB" ;; *) LINK="WiFi" ;; esac
PIDS=()
run() {  # run <tên> <lệnh...> : chạy nền, ghi log
  local name=$1; shift
  setsid "$@" > "logs/$name.log" 2>&1 < /dev/null &
  PIDS+=($!)
}
wait_for() {  # wait_for <tên> <chuỗi trong log> <giây> <gợi ý khi lỗi>
  printf "  %-10s" "$1"
  for ((i = 0; i < $3 * 2; i++)); do
    if grep -q -E "$2" "logs/$1.log"; then echo "OK"; return 0; fi
    kill -0 "${PIDS[-1]}" 2>/dev/null || break
    sleep 0.5
  done
  echo "LỖI"; grep -E "^!!|ERROR|Error" "logs/$1.log" | tail -5; echo "  -> $4 (xem logs/$1.log)"
  exit 1
}
stop_all() {
  trap - EXIT
  trap '' INT TERM   # bấm Ctrl+C lần nữa cũng chờ tắt xong, không để sót chương trình chạy ngầm
  echo; echo "Đang tắt..."
  for ((k = ${#PIDS[@]} - 1; k >= 0; k--)); do kill -INT -- "-${PIDS[k]}" 2>/dev/null; done
  sleep 3
  for p in "${PIDS[@]}"; do kill -KILL -- "-$p" 2>/dev/null; done
  leave_wifi
  echo "Đã tắt. Tay giữ nguyên tư thế: đỡ tay trước khi rút nguồn."
}
trap stop_all EXIT
trap 'exit 130' INT TERM

echo "Đỡ tay robot khi khởi động. Đang bật:"
run robot ./scripts/robot_real.sh
wait_for robot "activated.*gripper_controller" 40 "kiểm tra nguồn và cáp USB (hoặc WiFi) của ESP32"
# lỗi của ESP32 (sụt nguồn, lỏng USB, rớt WiFi) hiện ngay ở cửa sổ này, vì lúc đó tay giật lung tung
setsid bash -c 'tail -n 0 -F logs/robot.log 2>/dev/null |
  grep --line-buffered -oE "ESP32 rebooted.*|No data from the ESP32.*|The ESP32 is back.*|Weak or busy WiFi.*|Serial read failed.*" |
  while read -r l; do echo "!! $l"; done' &
PIDS+=($!)
run moveit ./scripts/moveit.sh
wait_for moveit "You can start planning now" 60 "chạy lại ./scripts/build.sh"
if [ -z "$NO_CAMERA" ]; then
  run camera ./scripts/camera.sh
  wait_for camera "Timer triggering" 20 "kiểm tra cáp USB camera"
  run vision ./scripts/vision.sh
  wait_for vision "YOLO model .* ready" 90 "chạy lại ./scripts/install_yolo.sh"
  [ -n "$DISPLAY$WAYLAND_DISPLAY" ] && run view ./scripts/view_camera.sh yolo
fi

ibvs() {  # chạy ở cửa sổ này; Ctrl+C dừng gắp và quay lại menu
  trap : INT
  ./scripts/ibvs.sh 2>&1 | tee -i logs/ibvs.log   # -i: Ctrl+C không tắt tee, để còn thấy dòng KẾT LUẬN
  trap 'exit 130' INT
}
home() {   # home_pose trong ibvs.yaml
  local pose
  pose=$(sed -n 's/^ *home_pose: *\(\[[^]]*\]\).*/\1/p' ros2_ws/src/arm_ibvs/config/ibvs.yaml)
  [ -n "$pose" ] || { echo "!! Không đọc được home_pose trong ros2_ws/src/arm_ibvs/config/ibvs.yaml"; return 1; }
  ( source scripts/_env.sh
    ros2 topic pub --once /arm_controller/joint_trajectory trajectory_msgs/msg/JointTrajectory \
      "{joint_names: [joint1, joint2, joint3, joint4, joint5], points: [{positions: $pose, velocities: [0,0,0,0,0], time_from_start: {sec: 6}}]}" ) > /dev/null 2>&1
  sleep 6.5
}
while true; do
  echo
  echo "=== Robot sẵn sàng (ESP32 nối bằng $LINK) ==="
  echo "  1  Gắp vật ở trên không, trước mặt tay (Ctrl+C để dừng)"
  echo "  2  Như phím 1 nhưng kẹp không đóng (Ctrl+C để dừng)"
  echo "  3  Về home"
  echo "  4  Về home rồi tắt"
  echo "  5  Bám theo vật cầm trên tay, không gắp (Ctrl+C để dừng)"
  echo "  6  Gắp vật nằm trên bàn, camera nhìn xuống (Ctrl+C để dừng)"
  read -r -p "Chọn: " c || exit 0
  case "$c" in
    1) ibvs ;;
    2) NO_GRIP=1 ibvs ;;
    3) home ;;
    4) home; exit 0 ;;
    5) FOLLOW=1 ibvs ;;
    6) AIR=0 ibvs ;;
  esac
done
