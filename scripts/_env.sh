# shared: source ROS 2 + this workspace
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source /opt/ros/humble/setup.bash
if [ -f "$REPO/ros2_ws/install/setup.bash" ]; then source "$REPO/ros2_ws/install/setup.bash"; fi
# Camera images (~900 KB/frame) lag badly on the default FastDDS (large messages get fragmented
# and dropped). CycloneDDS handles them fine. All scripts use the same middleware.
if [ -z "$RMW_IMPLEMENTATION" ] && [ -f /opt/ros/humble/lib/librmw_cyclonedds_cpp.so ]; then
  export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
fi
# (no ROS_LOCALHOST_ONLY: with CycloneDDS on Humble it breaks discovery unless loopback multicast is on)
# Every laptop gets its own ROS network number (10-99): two laptops on the same WiFi with the same number
# see each other's robot and both arms go wild. Set ROS_DOMAIN_ID yourself to connect laptops on purpose.
if [ -z "$ROS_DOMAIN_ID" ] && [ -r /etc/machine-id ]; then
  export ROS_DOMAIN_ID=$((16#$(head -c 4 /etc/machine-id) % 90 + 10))
fi
