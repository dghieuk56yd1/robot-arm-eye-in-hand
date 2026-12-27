"""Keyboard jog for the real/mock arm through MoveIt Servo (JointJog), no camera needed.

  ros2 run arm_ibvs arm_teleop

Keys:
  1..5      select joint (J1 base, J2 shoulder, J3 elbow, J4 wrist roll, J5 wrist pitch)
  w / s     move selected joint + / - (while held; release = stop)
  + / -     speed up / down
  o / c     gripper open / close
  p         print current joint positions (copy into ibvs.yaml as search_pose / place_pose)
  q         quit
"""
import select
import sys
import termios
import tty

import rclpy
from control_msgs.msg import JointJog
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray
from std_srvs.srv import Trigger

JOINTS = ["joint1", "joint2", "joint3", "joint4", "joint5"]


class Teleop(Node):
    def __init__(self):
        super().__init__("arm_teleop")
        self.declare_parameter("gripper_open", 0.0)
        self.declare_parameter("gripper_closed", 1.0)
        self.pub = self.create_publisher(JointJog, "/servo_node/delta_joint_cmds", 10)
        self.grip = self.create_publisher(Float64MultiArray, "/gripper_controller/commands", 10)
        self.create_subscription(JointState, "/joint_states", self.on_js, 10)
        self.cli = self.create_client(Trigger, "/servo_node/start_servo")
        self.q = {}
        self.sel = 0
        self.speed = 0.08  # rad/s, real speed of the arm

    def on_js(self, msg):
        self.q.update(zip(msg.name, msg.position))

    def start_servo(self):
        if self.cli.wait_for_service(timeout_sec=5.0):
            self.cli.call_async(Trigger.Request())
            self.get_logger().info("MoveIt Servo started")
        else:
            self.get_logger().warn("/servo_node/start_servo not available: is moveit.launch.py running?")

    def jog(self, v):
        m = JointJog()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = "base_link"
        m.joint_names = [JOINTS[self.sel]]
        m.velocities = [2.1 * float(v)]            # see jog_scale in ibvs.yaml
        self.pub.publish(m)

    def gripper(self, value):
        self.grip.publish(Float64MultiArray(data=[float(value)]))


def main():
    rclpy.init()
    node = Teleop()
    node.start_servo()
    print(__doc__)
    old = termios.tcgetattr(sys.stdin)
    tty.setcbreak(sys.stdin.fileno())
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.0)
            ready, _, _ = select.select([sys.stdin], [], [], 0.033)  # ~30 Hz
            key = sys.stdin.read(1) if ready else ""
            if key == "q":
                break
            if key in "12345" and key:
                node.sel = int(key) - 1
                print(f"selected {JOINTS[node.sel]}")
            elif key == "w":
                node.jog(node.speed)
            elif key == "s":
                node.jog(-node.speed)
            elif key == "+":
                node.speed = min(node.speed * 1.5, 1.5)
                print(f"speed {node.speed:.2f} rad/s")
            elif key == "-":
                node.speed = max(node.speed / 1.5, 0.05)
                print(f"speed {node.speed:.2f} rad/s")
            elif key == "o":
                node.gripper(node.get_parameter("gripper_open").value)
            elif key == "c":
                node.gripper(node.get_parameter("gripper_closed").value)
            elif key == "p":
                pose = [round(node.q.get(j, float("nan")), 3) for j in JOINTS]
                print(f"pose: {pose}")
            # no key -> nothing sent: Servo stops the joint after incoming_command_timeout
    finally:
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, old)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
