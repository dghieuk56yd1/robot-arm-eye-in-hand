#!/bin/bash
# Raspberry Pi: để Pi luôn phát WiFi robot-pi, kể cả sau khi khởi động lại, để điều khiển Pi từ laptop không cần dây LAN.
#   ./scripts/hotspot.sh on     bật      (laptop vào WiFi robot-pi, rồi: ssh <tên user>@192.168.4.2)
#   ./scripts/hotspot.sh off    tắt, Pi về WiFi cũ
# Không cần chạy cái này để gắp: start.sh tự bật WiFi khi chạy và tự tắt khi thoát.
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source "$ROOT/scripts/_hotspot.sh"
command -v nmcli > /dev/null || { echo "!! Chưa có nmcli (NetworkManager)"; exit 1; }
case "$1" in
  on)
    echo "WiFi \"$NET\", mật khẩu \"$KEY\". Laptop vào WiFi đó rồi: ssh $USER@192.168.4.2"
    over_wifi && echo "Kết nối từ xa này sắp mất, vào lại bằng cách trên."
    open_hotspot yes && echo "Pi đang phát WiFi \"$NET\"." ;;
  off)
    nmcli connection modify "$NET" connection.autoconnect no 2> /dev/null
    leave_wifi; echo "Đã tắt WiFi \"$NET\"." ;;
  *) sed -n '2,5s/^# \?//p' "$0"; exit 1 ;;
esac
