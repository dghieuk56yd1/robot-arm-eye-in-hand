# shared: source ROS 2 + this workspace
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
if [ -d "${ROBOT_ROS:-$HOME/robot-ros}/envs/robot" ] && [ ! -d /opt/ros/humble ]; then   # Raspberry Pi (install_pi.sh)
  export PI=1 MAMBA_ROOT_PREFIX="${ROBOT_ROS:-$HOME/robot-ros}" MAMBA_EXE="${ROBOT_ROS:-$HOME/robot-ros}/micromamba"
  if [ "$CONDA_PREFIX" != "$MAMBA_ROOT_PREFIX/envs/robot" ]; then
    eval "$("$MAMBA_EXE" shell hook -s bash)"; micromamba activate robot
  fi
  export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_cyclonedds_cpp}"
  # Idle threads sleep instead of spinning: camera driver and YOLO took the processor away from each other,
  # on a test computer with 4 ARM cores YOLO did 3 pictures per second instead of 16.
  export OMP_WAIT_POLICY=PASSIVE KMP_BLOCKTIME=0
else
  source /opt/ros/humble/setup.bash
fi
if [ -f "$REPO/ros2_ws/install/setup.bash" ]; then source "$REPO/ros2_ws/install/setup.bash"; fi
# Camera images (~900 KB/frame) lag badly on the default FastDDS (large messages get fragmented
# and dropped). CycloneDDS handles them fine. All scripts use the same middleware.
if [ -z "$RMW_IMPLEMENTATION" ] && [ -f /opt/ros/humble/lib/librmw_cyclonedds_cpp.so ]; then
  export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
fi
# Every laptop gets its own ROS network number (10-99): two laptops on the same WiFi with the same number
# see each other's robot and both arms go wild.
if [ -z "$ROS_DOMAIN_ID" ] && [ -r /etc/machine-id ]; then
  export ROS_DOMAIN_ID=$((16#$(head -c 4 /etc/machine-id) % 90 + 10))
fi
# The programs talk to each other inside this laptop only. Over the network card all of them went silent whenever
# the WiFi dropped, and the pictures would fill the ESP32's WiFi. (ROS_LOCALHOST_ONLY=1 instead breaks discovery with
# CycloneDDS on Humble.) To connect laptops on purpose: the same ROS_DOMAIN_ID and an empty CYCLONEDDS_URI= on both.
export CYCLONEDDS_URI="${CYCLONEDDS_URI-<CycloneDDS><Domain>
  <General><Interfaces><NetworkInterface name=\"lo\"/></Interfaces><AllowMulticast>false</AllowMulticast></General>
  <Discovery><ParticipantIndex>auto</ParticipantIndex><MaxAutoParticipantIndex>50</MaxAutoParticipantIndex>
    <Peers><Peer address=\"localhost\"/></Peers></Discovery></Domain></CycloneDDS>}"
