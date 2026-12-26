#!/bin/bash
# Cài mọi thứ cho một máy Ubuntu 22.04 mới (chạy 1 lần):   ./scripts/install.sh
set -e
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
. /etc/os-release
if [ "$VERSION_ID" != "22.04" ]; then echo "!! Cần Ubuntu 22.04 (máy này: $PRETTY_NAME)"; exit 1; fi
if [ "$(id -u)" = 0 ]; then echo "!! Đừng chạy bằng sudo/root, script tự hỏi mật khẩu khi cần"; exit 1; fi

echo "=== 1/6 ROS 2 Humble ==="
sudo apt-get update
sudo apt-get install -y curl ca-certificates software-properties-common
if [ ! -f /opt/ros/humble/setup.bash ]; then
  sudo add-apt-repository -y universe
  sudo curl -fsSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key -o /usr/share/keyrings/ros-archive-keyring.gpg
  echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu $UBUNTU_CODENAME main" \
    | sudo tee /etc/apt/sources.list.d/ros2.list >/dev/null
  sudo apt-get update
  sudo apt-get install -y ros-humble-desktop
fi

echo "=== 2/6 Thư viện ROS và công cụ ==="
sudo apt-get install -y python3-pip python3-serial python3-rosdep python3-colcon-common-extensions build-essential \
  v4l-utils psmisc ros-humble-moveit ros-humble-moveit-servo ros-humble-pick-ik ros-humble-ros2-control \
  ros-humble-ros2-controllers ros-humble-usb-cam ros-humble-image-transport-plugins ros-humble-rqt-image-view \
  ros-humble-camera-calibration ros-humble-vision-msgs ros-humble-xacro ros-humble-rmw-cyclonedds-cpp
[ -f /etc/ros/rosdep/sources.list.d/20-default.list ] || sudo rosdep init
rosdep update --rosdistro humble

echo "=== 3/6 YOLO + ByteTrack (tải khoảng 3 GB) ==="
"$REPO/scripts/install_yolo.sh"

echo "=== 4/6 Mô hình nhận dạng và giọng nói ==="
for m in yolov8s mobile_sam; do
  [ -s "$REPO/$m.pt" ] || { curl -fL -o "$REPO/$m.pt.tmp" "https://github.com/ultralytics/assets/releases/download/v8.3.0/$m.pt" && mv "$REPO/$m.pt.tmp" "$REPO/$m.pt"; }
done

"$REPO/scripts/install_voice.sh" || echo "!! Chưa cài được giọng nói, robot vẫn chạy. Thử lại sau: ./scripts/install_voice.sh"

echo "=== 5/6 PlatformIO (nạp firmware) và quyền cổng USB ==="
python3 -m pip install --user platformio
sudo usermod -aG dialout,video "$USER"
[ -f /etc/udev/rules.d/99-platformio-udev.rules ] || \
  sudo curl -fsSL https://raw.githubusercontent.com/platformio/platformio-core/develop/platformio/assets/system/99-platformio-udev.rules -o /etc/udev/rules.d/99-platformio-udev.rules
# brltty (màn hình chữ nổi) chiếm cổng USB của ESP32 (CH340/CP210x): không hiện /dev/ttyUSB0
if dpkg -s brltty 2>/dev/null | grep -q "^Status: install ok installed"; then sudo apt-get remove -y brltty; fi
sudo udevadm control --reload-rules && sudo udevadm trigger

echo "=== 6/6 Build ==="
"$REPO/scripts/build.sh"
echo
echo "XONG. Khởi động lại máy một lần (để nhận quyền cổng USB), rồi:"
echo "  ./scripts/flash.sh     nạp firmware cho ESP32 (chỉ lần đầu)"
echo "  ./scripts/start.sh     chạy robot"
