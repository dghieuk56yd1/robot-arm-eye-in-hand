# shared, called by _port.sh and hotspot.sh on a Raspberry Pi: the Pi opens a WiFi network that the ESP32 joins by itself.
# PORT = the address of the ESP32 there. Laptops can join it too: ssh <user>@192.168.4.2
PORT=192.168.4.1
CONFIG="$ROOT/firmware/esp32_arm_controller/include/config.h"
NET="$(sed -n 's/^constexpr char PI_WIFI_NAME\[\] = "\(.*\)";.*/\1/p' "$CONFIG")"
KEY="$(sed -n 's/^constexpr char WIFI_PASSWORD\[\] = "\(.*\)";.*/\1/p' "$CONFIG")"
CHANNEL="$(sed -n 's/^constexpr int WIFI_CHANNEL = \([0-9]*\);.*/\1/p' "$CONFIG")"

hotspot_on() { nmcli -g GENERAL.STATE connection show "$NET" 2> /dev/null | grep -qx activated; }

leave_wifi() { nmcli connection down "$NET"; } > /dev/null 2>&1   # the Pi goes back to its usual WiFi

# the Pi is used from another computer over the WiFi that ends when the Pi opens its own
over_wifi() {
  local net
  net=$(ip -br addr 2> /dev/null | awk -v ip="$(cut -d' ' -f3 <<< "$SSH_CONNECTION")" 'ip && index($0, " " ip "/") {print $1}')
  [ -n "$net" ] && [ -d "/sys/class/net/$net/wireless" ]
}

open_hotspot() {   # open_hotspot <yes|no>: also after each start of the Pi?
  local card error
  nmcli radio wifi on 2> /dev/null
  card=$(nmcli -g DEVICE,TYPE device 2> /dev/null | awk -F: '$2 == "wifi" {print $1; exit}')
  [ -n "$card" ] || { echo "!! Không thấy card WiFi của Pi (WiFi đang bị tắt?)"; return 1; }
  nmcli connection show "$NET" > /dev/null 2>&1 ||
    nmcli connection add type wifi ifname "$card" con-name "$NET" ssid "$NET" autoconnect no > /dev/null || return 1
  # 2.4 GHz and WPA2: the ESP32 knows no other band; pmf 1 = off, some Pi WiFi drivers refuse clients with it.
  # shared: gives addresses to laptops that join, and the Internet of a LAN cable
  nmcli connection modify "$NET" 802-11-wireless.mode ap 802-11-wireless.band bg 802-11-wireless.channel "$CHANNEL" \
    802-11-wireless.powersave 2 wifi-sec.key-mgmt wpa-psk wifi-sec.proto rsn wifi-sec.pairwise ccmp wifi-sec.group ccmp \
    wifi-sec.pmf 1 wifi-sec.psk "$KEY" ipv4.method shared ipv4.addresses 192.168.4.2/24 ipv6.method disabled \
    connection.autoconnect "$1" connection.autoconnect-priority 20 || return 1
  error=$(nmcli --wait 20 connection up "$NET" 2>&1 > /dev/null) || {
    echo "!! Pi không phát được WiFi \"$NET\": $error"
    echo "   Thường do chưa chọn quốc gia: sudo raspi-config -> Localisation Options -> WLAN Country -> VN, rồi khởi động lại Pi."
    return 1
  }
}

use_hotspot() {
  [ -n "$WIFI" ] || echo "Không thấy cáp USB của ESP32"
  if hotspot_on; then
    leave_wifi() { :; }   # opened by hotspot.sh or by start.sh in another window: stays open after this script
  else
    if over_wifi; then
      echo "!! Bạn đang điều khiển Pi từ xa qua WiFi: Pi phát WiFi \"$NET\" thì mất kết nối này."
      echo "   Chạy ./scripts/hotspot.sh on, cho laptop vào WiFi \"$NET\", vào lại Pi bằng: ssh $USER@192.168.4.2"
      return 1
    fi
    echo "Pi phát WiFi \"$NET\" (lúc này Pi rời WiFi cũ, cần Internet thì cắm dây LAN)..."
    trap leave_wifi EXIT
    open_hotspot no || return 1
  fi
  echo "Đợi ESP32 vào WiFi \"$NET\"..."
  python3 "$ROOT/tools/wifi_link.py" $PORT 40 || {
    echo "!! ESP32 chưa vào WiFi \"$NET\": có điện chưa (củ sạc)? Đã nạp firmware 6 trở lên chưa (./scripts/flash.sh trên laptop)?"
    echo "   Mật khẩu trong config.h của Pi và của bản đã nạp phải giống nhau. Hoặc cắm cáp USB của ESP32 vào Pi rồi chạy lại."
    return 1
  }
}
