# shared, called by _port.sh: join the WiFi that the ESP32 opens; PORT = the address of the ESP32 there.
# When the script ends, the laptop goes back to its usual WiFi.
PORT=192.168.4.1
CONFIG="$ROOT/firmware/esp32_arm_controller/include/config.h"
NET="$(sed -n 's/^constexpr char WIFI_NAME\[\] = "\(.*\)";.*/\1/p' "$CONFIG")"
KEY="$(sed -n 's/^constexpr char WIFI_PASSWORD\[\] = "\(.*\)";.*/\1/p' "$CONFIG")"

leave_wifi() {
  nmcli connection modify "$NET" connection.autoconnect no
  nmcli connection down "$NET"
} > /dev/null 2>&1

joined() { nmcli -g GENERAL.STATE connection show "$NET" 2> /dev/null | grep -qx activated; }

join_wifi() {
  local i net
  # used from another computer over the same WiFi (SSH, VNC): the connection would end with the change of network
  net=$(ip -br addr 2> /dev/null | awk -v ip="$(cut -d' ' -f3 <<< "$SSH_CONNECTION")" 'ip && index($0, " " ip "/") {print $1}')
  if [ -n "$net" ] && [ -d "/sys/class/net/$net/wireless" ]; then
    echo "!! Bạn đang điều khiển máy này từ xa qua WiFi: đổi sang WiFi \"$NET\" thì mất kết nối. Cắm dây LAN hoặc cắm màn hình rồi chạy lại."
    exit 1
  fi
  nmcli radio wifi on 2> /dev/null
  for ((i = 0; i < 6; i++)); do   # each scan takes some seconds
    nmcli -g SSID device wifi list --rescan yes 2> /dev/null | grep -qxF "$NET" && break
    sleep 1
  done
  if [ $i = 6 ]; then
    echo "!! Không thấy WiFi \"$NET\": ESP32 có điện chưa (củ sạc, pin dự phòng)? Đã nạp firmware mới chưa (./scripts/flash.sh)?"
    echo "   Raspberry Pi đang phát WiFi thì ESP32 vào Pi: tắt Pi, đợi 15 giây rồi chạy lại."
    echo "   Muốn chạy bằng dây thì cắm cáp USB của ESP32 vào máy rồi chạy lại."
    exit 1
  fi
  nmcli connection show "$NET" > /dev/null 2>&1 ||
    nmcli connection add type wifi ifname "*" con-name "$NET" ssid "$NET" > /dev/null
  # comes back by itself after a drop-out; no power saving (it holds packets back);
  # never-default: with a LAN cable or a phone on USB the laptop keeps its Internet
  nmcli connection modify "$NET" wifi-sec.key-mgmt wpa-psk wifi-sec.psk "$KEY" wifi.powersave 2 \
    ipv4.never-default yes ipv4.ignore-auto-dns yes ipv6.method disabled \
    connection.autoconnect yes connection.autoconnect-priority 10
  trap leave_wifi EXIT
  nmcli --wait 20 connection up "$NET" > /dev/null
}

[ -n "$WIFI" ] || echo "Không thấy cáp USB của ESP32"
echo "Nối với ESP32 qua WiFi \"$NET\" (lúc này máy không vào Internet bằng WiFi được)..."
if ! python3 "$ROOT/tools/wifi_link.py" $PORT 1; then
  # joined, but no answer: do not join again, start.sh in another window may be driving the arm over this WiFi
  joined || join_wifi || {
    echo "!! Chưa tự vào được WiFi \"$NET\". Bấm biểu tượng WiFi của Ubuntu, chọn \"$NET\", mật khẩu \"$KEY\", rồi chạy lại."
    exit 1
  }
  python3 "$ROOT/tools/wifi_link.py" $PORT 6 || {
    echo "!! Đã vào WiFi \"$NET\" nhưng ESP32 không trả lời: start.sh đang chạy ở cửa sổ khác? Nếu không, rút điện ESP32 rồi cắm lại."
    exit 1
  }
fi
trap leave_wifi EXIT
