#!/bin/bash
# Cài mọi thứ lên Raspberry Pi 5 (Raspberry Pi OS 64-bit), để Pi chạy robot thay laptop (chạy 1 lần):   ./scripts/install_pi.sh
# There is no ROS 2 Humble for the Pi's system: it comes from RoboStack, in a folder of its own (~/robot-ros).
# The versions are fixed in pi/packages.lock; NEW=1 ./scripts/install_pi.sh takes the newest ones instead.
set -e
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
ROBOT_ROS="${ROBOT_ROS:-$HOME/robot-ros}"
[ "$(uname -m)" = aarch64 ] && [ "$(getconf LONG_BIT)" = 64 ] || { echo "!! Script này cho Raspberry Pi với hệ điều hành 64-bit. Laptop Ubuntu 22.04: ./scripts/install.sh"; exit 1; }
[ "$(id -u)" != 0 ] || { echo "!! Đừng chạy bằng sudo/root, script tự hỏi mật khẩu khi cần"; exit 1; }
[ "$(awk '/MemTotal/ {print int($2 / 1024)}' /proc/meminfo)" -gt 3500 ] || echo "!! Pi này dưới 4 GB RAM, robot dễ bị treo"
[ "$(df --output=avail -BG "$HOME" | tail -1 | tr -dc 0-9)" -ge 8 ] || { echo "!! Thẻ nhớ cần trống ít nhất 8 GB"; exit 1; }

echo "=== 1/5 Công cụ hệ thống ==="
sudo apt-get update
sudo apt-get install -y curl ca-certificates git v4l-utils psmisc network-manager dnsmasq-base nftables

echo "=== 2/5 ROS 2 Humble, MoveIt, YOLO (tải khoảng 1 GB) ==="
mkdir -p "$ROBOT_ROS"
curl -fsSL -o "$ROBOT_ROS/micromamba" https://github.com/mamba-org/micromamba-releases/releases/latest/download/micromamba-linux-aarch64
chmod +x "$ROBOT_ROS/micromamba"
export MAMBA_ROOT_PREFIX="$ROBOT_ROS"
if [ -n "$NEW" ]; then
  mapfile -t LIST < <(grep -v '^#' "$REPO/pi/packages.txt")
  "$ROBOT_ROS/micromamba" create -y -q -n robot --override-channels -c robostack-humble -c conda-forge "${LIST[@]}"
else
  "$ROBOT_ROS/micromamba" create -y -q -n robot --file "$REPO/pi/packages.lock"
fi
"$ROBOT_ROS/micromamba" clean -y -q --tarballs || true
source "$REPO/scripts/_env.sh"
# ncnn: runs YOLO on the Pi's processor faster than PyTorch; pnnx converts the model (the version that ultralytics asks for)
python3 -m pip install -q --no-deps ncnn pnnx==20260526 portalocker

echo "=== 3/5 Build ==="
"$REPO/scripts/build.sh"

echo "=== 4/5 Chuyển model nhận dạng sang dạng chạy nhanh trên Pi ==="
"$REPO/scripts/vision.sh" --convert

echo "=== 5/5 Quyền camera, cổng USB, WiFi ==="
for g in dialout video netdev; do getent group $g > /dev/null && sudo usermod -aG $g "$USER"; done
if dpkg -s brltty 2>/dev/null | grep -q "^Status: install ok installed"; then sudo apt-get remove -y brltty; fi
# start.sh opens the WiFi for the ESP32 by itself: without a password, also when the Pi is used from another computer
if [ -d /etc/polkit-1/rules.d ] || sudo test -d /etc/polkit-1/rules.d; then
  sudo tee /etc/polkit-1/rules.d/50-robot-arm.rules > /dev/null << 'RULE'
polkit.addRule(function(action, subject) {
  if (action.id.indexOf("org.freedesktop.NetworkManager.") == 0 && subject.isInGroup("netdev")) return polkit.Result.YES;
});
RULE
fi
echo
echo "XONG. Khởi động lại Pi một lần, rồi:   ./scripts/start.sh"
