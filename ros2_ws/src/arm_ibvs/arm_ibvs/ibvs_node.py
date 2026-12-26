"""IBVS pick-and-place state machine on top of MoveIt Servo (JointJog input).

SEARCH -> ALIGN (centre target) -> APPROACH (IBVS incl. depth) -> REACH (blind move along
tool z) -> GRASP -> LIFT -> PLACE -> RELEASE -> SEARCH
"""
import math
import time
import xml.etree.ElementTree as ET
from enum import Enum

import numpy as np
import rclpy
from control_msgs.msg import JointJog
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import CameraInfo, JointState, Range
from std_msgs.msg import Float64MultiArray, String
from std_srvs.srv import Trigger
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from vision_msgs.msg import Detection2D

from arm_ibvs.ibvs import ground_axis, ibvs_joint_velocity, mean_axis, parse_objects
from arm_ibvs.kinematics import Chain
from arm_ibvs.planner import jaw_yaw, plan_line, plan_twist, time_path, wrap_half


class S(Enum):
    WAIT = 0
    SEARCH_GOTO = 1
    SEARCH_SWEEP = 2
    ALIGN = 3
    APPROACH = 4
    REACH = 5
    TWIST = 11
    GRASP = 6
    LIFT = 7
    PLACE = 8
    RELEASE = 9
    IDLE = 10
    HOME = 12


class IbvsNode(Node):
    def __init__(self):
        super().__init__("ibvs_node")
        d = self.declare_parameter
        d("arm_joints", ["joint1", "joint2", "joint3", "joint4", "joint5"])
        d("locked_joints", ["joint4"])          # not used by IBVS (keeps the wrist roll fixed)
        d("base_frame", "base_link")
        d("camera_frame", "camera_optical_frame")
        d("tool_frame", "tool0")
        d("rate", 30.0)
        d("auto_start", True)
        # IBVS
        d("gain", 0.8)
        d("damping", 0.03)
        d("max_joint_vel", 0.6)
        d("target_offset_px", [0.0, 0.0])      # desired target pixel = principal point + offset
        d("grasp_back", 0.0)                   # m: grasp this much closer to the base than taught
        d("grasp_right", 0.0)                  # m: ... and this much to the right (seen from the base)
        d("align_tol", 0.03)                   # normalized image error
        d("align_cycles", 10)
        d("depth_source", "plane")             # plane (FK + table plane) | sonar
        d("object_height", 0.02)               # m above the table of the object point YOLO sees
        d("grasp_depth", 0.08)                 # m, Z* at the end of APPROACH (same source as depth)
        d("depth_tol", 0.01)
        d("object_width_m", 0.06)              # fallback depth from bbox width when range invalid
        d("range_max_age", 0.3)
        d("target_timeout", 0.7)
        d("lost_hold", 2.0)
        d("blind_finish", 0.04)
        d("limit_margin", 0.08)
        d("goto_max_vel", 0.5)                 # rad/s peak, search / place moves
        d("goto_max_acc", 0.8)                 # rad/s^2 peak, search / place moves
        d("jog_scale", 1.0)                    # Servo moves slower than asked: ask for more
        d("goto_timeout", 40.0)                # s to reach the search pose before searching anyway
        d("min_tool_z", 0.020)                 # m: REACH never takes the finger tips lower than this
        d("use_wrist_roll", True)              # turn the fingers with joint4 to follow a lying bottle
        d("jog_filter", 0.35)                  # 1 = none, lower = smoother but later IBVS motion
        # motions
        d("reach_distance", 0.05)              # blind move along tool z after APPROACH
        d("reach_speed", 0.03)
        d("lift_distance", 0.08)
        d("lift_speed", 0.05)
        d("pose_tol", 0.03)
        d("search_pose", [0.0, 0.0, 1.38, 0.0, 1.45])
        d("place_pose", [-1.339, 0.639, 0.827, 0.0, 1.346])
        d("sweep_amplitude", 1.2)
        d("sweep_speed", 0.3)
        d("gripper_open", 0.0)
        d("gripper_closed", 1.0)
        d("objects", [""])                     # per class: "bottle height=0.02 grip=57 min_z=.. back=.. right=.."
        d("overrides", [""])                   # names set on the command line: win over the table
        d("gripper_wait", 1.0)
        # command mode (voice): wait for "pick <class>" | "stop" | "home" | "open" on /arm/command,
        # keep picking that object (search again after every place) until "home", "stop" or another "pick"
        d("wait_command", False)
        d("find_notice", 30.0)                 # s without seeing the named object before saying so
        # topics
        d("trajectory_topic", "/arm_controller/joint_trajectory")
        d("jog_topic", "/servo_node/delta_joint_cmds")
        d("gripper_topic", "/gripper_controller/commands")
        d("start_servo_service", "/servo_node/start_servo")
        g = lambda n: self.get_parameter(n).value  # noqa: E731
        self.g = g

        self.objects = parse_objects(g("objects"))
        self.over = set(g("overrides"))
        self.cls = ""
        self.arm_joints = list(g("arm_joints"))
        self.ibvs_joints = [j for j in self.arm_joints if j not in g("locked_joints")]
        self.q = {}
        self.cam_chain = None
        self.tool_chain = None
        self.fx = self.fy = None
        self.cx = self.cy = None
        self.target = None
        self.target_t = -1e9
        self.range = None
        self.range_t = -1e9

        self.state = S.WAIT
        self.state_t = self.now()
        self.align_count = 0
        self.path, self.path_goal = [], None
        self.axis, self.axis_t = [], -1.0      # directions of the object on the table
        self.twist_down = self.twist_pose = None
        self.jog_f = None                      # low-pass filtered IBVS joint velocity
        self.servo_started = False
        self.pose_err = 0.0
        self.qd = {}
        self.goal, self.goal_end = None, 0.0   # running trajectory
        self.last_jog = -1e9
        self.jogging = False
        self.sweep_side = 1.0
        self.limits = {}
        self.range_hist = []
        self.command_mode = bool(g("wait_command"))
        self.enabled = bool(g("auto_start")) and not self.command_mode
        self.want = ""                         # only this class may be picked ("" = any)
        self.find_t0 = 0.0                     # looking since; inf = already said "not seen"
        self.next_cmd = ""                     # command to run once the object in the gripper is placed

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, "/robot_description", self.on_urdf, latched)
        self.create_subscription(JointState, "/joint_states", self.on_js, 10)
        self.create_subscription(CameraInfo, "/camera/camera_info", self.on_info,
                                 qos_profile_sensor_data)
        self.create_subscription(Detection2D, "/vision/target", self.on_target, 10)
        self.create_subscription(Range, "/ultrasonic/range", self.on_range, qos_profile_sensor_data)

        self.pub_jog = self.create_publisher(JointJog, g("jog_topic"), 10)
        self.pub_traj = self.create_publisher(JointTrajectory, g("trajectory_topic"), 10)
        self.pub_grip = self.create_publisher(Float64MultiArray, g("gripper_topic"), 10)
        self.pub_state = self.create_publisher(String, "/ibvs/state", 10)
        self.pub_want = self.create_publisher(String, "/vision/wanted", latched)
        self.pub_want.publish(String(data=""))
        self.pub_say = self.create_publisher(String, "/arm/say", 10)
        if self.command_mode:
            self.create_subscription(String, "/arm/command", self.on_command, 10)
        self.servo_cli = self.create_client(Trigger, g("start_servo_service"))
        self.create_service(Trigger, "~/start", self.srv_start)
        self.create_service(Trigger, "~/stop", self.srv_stop)

        self.create_timer(1.0 / g("rate"), self.step)
        self.get_logger().info("IBVS node up, waiting for robot_description / joint_states")

    # ------------------------------------------------------------------ callbacks
    def now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def on_urdf(self, msg: String):
        try:
            self.cam_chain = Chain(msg.data, self.g("base_frame"), self.g("camera_frame"))
            self.tool_chain = Chain(msg.data, self.g("base_frame"), self.g("tool_frame"))
            self.limits = {}
            for j in ET.fromstring(msg.data).findall("joint"):
                lim = j.find("limit")
                if lim is not None and lim.get("lower") is not None:
                    self.limits[j.get("name")] = (float(lim.get("lower")), float(lim.get("upper")))
        except (ValueError, ET.ParseError) as exc:
            self.get_logger().error(f"URDF chain error: {exc}")

    def on_js(self, msg: JointState):
        for n, p in zip(msg.name, msg.position):
            self.q[n] = p
        for n, v in zip(msg.name, msg.velocity):
            self.qd[n] = v

    def on_info(self, msg: CameraInfo):
        if msg.k[0] > 0:
            self.fx, self.fy, self.cx, self.cy = msg.k[0], msg.k[4], msg.k[2], msg.k[5]

    def on_target(self, msg: Detection2D):
        if self.want and not (msg.results and msg.results[0].hypothesis.class_id == self.want):
            return                             # still the previous object: YOLO has not switched yet
        # the class is fixed while the arm is grasping / carrying
        if msg.results and self.state in (S.WAIT, S.IDLE, S.SEARCH_GOTO, S.SEARCH_SWEEP, S.ALIGN):
            cls = msg.results[0].hypothesis.class_id
            if cls != self.cls:
                self.cls = cls
                self.get_logger().info(f"target is '{cls}': {self.objects.get(cls, 'default settings')}")
        self.target = msg
        self.target_t = self.now()

    def on_range(self, msg: Range):
        if math.isfinite(msg.range) and msg.min_range <= msg.range <= msg.max_range:
            self.range = msg.range
            self.range_t = self.now()
            self.range_hist = (self.range_hist + [msg.range])[-5:]

    def srv_start(self, _req, res):
        self.enabled = True
        self.set_state(S.SEARCH_GOTO)
        res.success = True
        return res

    def srv_stop(self, _req, res):
        self.halt()
        res.success = True
        return res

    def halt(self):
        """Stop moving, keep the gripper as it is, wait for the next command."""
        self.enabled = False
        self.next_cmd = ""
        self.stop()
        self.hold()
        self.set_state(S.IDLE)

    def say(self, text: str):
        """Short message for the person at the robot (shown by the voice node)."""
        self.get_logger().info(text)
        self.pub_say.publish(String(data=text))

    def finish(self, text: str):
        self.enabled = False
        self.set_state(S.IDLE)
        self.say(text)

    def start_command(self, verb: str, cls: str):
        self.next_cmd = ""
        self.stop()
        self.hold()
        self.enabled = True
        if verb == "home":
            self.set_state(S.HOME)
            self.say("Đang về home")
            return
        self.want = self.cls = cls
        self.target = None
        self.pub_want.publish(String(data=cls))
        self.gripper(self.g("gripper_open"))
        self.find_t0 = self.now()
        self.set_state(S.SEARCH_GOTO)
        self.say(f"Đang tìm: {cls}")

    def on_command(self, msg: String):
        verb, _, cls = msg.data.strip().partition(" ")
        if verb == "stop":
            self.halt()
            self.say("Đã dừng")
        elif not self.ready():
            self.say("Robot chưa sẵn sàng, thử lại sau vài giây")
        elif verb == "pick" and cls not in self.objects:
            self.say(f"Chưa có thông số gắp cho '{cls}' trong ibvs.yaml")
        elif verb in ("pick", "home"):
            if self.enabled and self.state in (S.TWIST, S.REACH, S.GRASP, S.LIFT, S.PLACE, S.RELEASE):
                # fingers around the object or holding it: turning away now would knock or drop it
                self.next_cmd = msg.data.strip()
                self.say("Đặt vật xong sẽ " + (f"chuyển sang: {cls}" if verb == "pick" else "về home"))
            elif verb == "pick" and self.enabled and cls == self.want and self.state != S.HOME:
                self.say(f"Đang gắp: {cls}")
            else:
                self.start_command(verb, cls)
        elif self.enabled:
            self.say("Đang bận, nói 'dừng lại' trước")
        elif verb == "open":
            self.gripper(self.g("gripper_open"))
            self.say("Đã mở kẹp")

    # ------------------------------------------------------------------ helpers
    def set_state(self, s: S):
        if s != self.state:
            self.get_logger().info(f"{self.state.name} -> {s.name}")
        self.state = s
        self.state_t = self.now()
        self.align_count = 0

    def ready(self) -> bool:
        return (self.cam_chain is not None and self.fx is not None
                and all(j in self.q for j in self.arm_joints))

    def target_fresh(self) -> bool:
        return self.target is not None and self.now() - self.target_t < self.g("target_timeout")

    def depth(self) -> float:
        """Depth Z of the target along the optical axis.

        plane (default): intersect the camera ray through the target pixel with the table plane
        at the object's height, using the arm's forward kinematics. Smooth and drift-free once
        the joints are calibrated. The sonar looks at the table at a slant beside the object and
        jumped 0.19 -> 1.1 m, which made APPROACH diverge.
        sonar: median of the last HC-SR04 readings (fallback: bbox size)."""
        if self.g("depth_source") == "plane":
            t = self.target.bbox.center.position
            T = self.cam_chain.fk(self.q)
            d = T[:3, :3] @ np.array([(t.x - self.cx) / self.fx, (t.y - self.cy) / self.fy, 1.0])
            if d[2] < -1e-3:
                z = (self.obj("height", "object_height") - T[2, 3]) / d[2]
                if 0.02 < z < 1.0:
                    return float(z)
        elif self.now() - self.range_t < self.g("range_max_age") and self.range_hist:
            return float(np.median(self.range_hist))
        # fallback: pinhole size model
        w = max(self.target.bbox.size_x, 1.0)
        return self.fx * self.g("object_width_m") / w

    def depth_left(self):
        """Depth still to go down to the pre-grasp depth, or None without a usable estimate."""
        if self.target is None:
            return None
        return self.depth() - self.g("grasp_depth")

    def features(self):
        t = self.target.bbox.center.position
        off = self.g("target_offset_px")
        x = (t.x - self.cx) / self.fx
        y = (t.y - self.cy) / self.fy
        # image up = away from the base, image right = right seen from the base: moving the gripper
        # back / right moves the object up / left in the image, by shift / Z*
        z_star = self.g("grasp_depth")
        x_star = off[0] / self.fx - self.obj("right", "grasp_right") / z_star
        y_star = off[1] / self.fy - self.obj("back", "grasp_back") / z_star
        return np.array([x, y, self.depth()]), np.array([x_star, y_star, self.g("grasp_depth")])

    def jog(self, names, vels):
        if not self.jogging and not any(abs(v) > 1e-6 for v in vels):
            return                                 # see stop(): no zero jogs to an idle Servo
        m = JointJog()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = self.g("base_frame")
        m.joint_names = list(names)
        m.velocities = [float(v) * self.g("jog_scale") for v in vels]
        self.last_jog = self.now()
        self.jogging = any(abs(v) > 1e-6 for v in vels)
        self.pub_jog.publish(m)

    def stop(self):
        """Stop a jog that is still running. Never send zero jogs to an idle Servo: it answers with
        the position of its LAST jog, which after a trajectory threw the base back at full speed."""
        if self.jogging and self.now() - self.last_jog < 0.15:
            self.jog(self.arm_joints, [0.0] * len(self.arm_joints))
        self.jogging = False

    def send_trajectory(self, pose, duration: float):
        """One smooth move (starts and ends at rest) executed by the trajectory controller."""
        m = JointTrajectory()
        m.joint_names = list(self.arm_joints)
        p = JointTrajectoryPoint()
        p.positions = [float(v) for v in pose]
        p.velocities = [0.0] * len(self.arm_joints)
        p.time_from_start = Duration(seconds=duration).to_msg()
        m.points = [p]
        self.pub_traj.publish(m)

    def goto_pose(self, pose, vmax=None) -> bool:
        """Move to a joint pose with one trajectory (Servo would be slow and jerky for this);
        call it every step, returns True when reached."""
        now = self.now()
        err = np.array(pose) - np.array([self.q[j] for j in self.arm_joints])
        self.pose_err = float(np.max(np.abs(err)))
        if self.goal is None or list(pose) != self.goal:
            # Servo still sends "halt" points for a moment after the last jog: wait them out
            if now - self.last_jog < 0.5:
                return False
            # cubic: peak speed 1.5 d/T, peak acceleration 6 d/T^2
            d = self.pose_err
            dur = max(0.6, 1.5 * d / (vmax or self.g("goto_max_vel")), math.sqrt(6 * d / self.g("goto_max_acc")))
            self.goal, self.goal_end = list(pose), now + dur
            self.send_trajectory(pose, dur)
            return False
        if self.pose_err < self.g("pose_tol") and now > self.goal_end:
            self.goal = None
            return True
        if now > self.goal_end + 2.0:
            self.goal = None                       # interrupted: send it again
        return False

    def hold(self):
        """Stop a running trajectory softly."""
        if self.goal is not None:
            self.goal = None
            self.send_trajectory([self.q[j] + 0.25 * self.qd.get(j, 0.0) for j in self.arm_joints], 0.5)

    def start_path(self, path, length: float, speed: float):
        """Prepare a smooth move along joint path `path` (see planner.py); run it with follow_path()."""
        self.path = time_path(path, self.arm_joints, length, speed, self.g("goto_max_vel"))
        self.path_goal = [path[-1][j] for j in self.arm_joints]
        self.goal = None

    def follow_path(self) -> bool:
        """Call every step; True when the path is finished."""
        now = self.now()
        if self.goal is None:
            if now - self.last_jog < 0.5:
                return False                       # Servo's last halt points, see goto_pose
            if not self.path:
                return True
            m = JointTrajectory()
            m.joint_names = list(self.arm_joints)
            for t, pos, vel in self.path:
                p = JointTrajectoryPoint()
                p.positions, p.velocities = pos, vel
                p.time_from_start = Duration(seconds=t).to_msg()
                m.points.append(p)
            self.pub_traj.publish(m)
            self.goal, self.goal_end = self.path_goal, now + self.path[-1][0]
            return False
        if now < self.goal_end + 0.1:
            return False
        self.goal = None
        z = self.tool_chain.fk(self.q)[2, 3]
        self.get_logger().info(f"{self.state.name} finished, finger tips {z * 100:.1f} cm above the table")
        return True

    def tool_pose(self, q):
        return self.tool_chain.fk(q)

    def add_axis_sample(self):
        """Collect the direction in which the object lies on the table (from the YOLO mask)."""
        c = self.target.bbox.center
        if self.target_t == self.axis_t or not math.isfinite(c.theta):
            return
        self.axis_t = self.target_t
        a = ground_axis(self.cam_chain.fk(self.q), (c.position.x - self.cx) / self.fx,
                        (c.position.y - self.cy) / self.fy, c.theta, self.obj("height", "object_height"))
        if a is not None:
            self.axis = (self.axis + [a])[-15:]

    def start_reach(self, distance: float):
        """Plan the way down: straight along the gripper, or first turned with joint4 so that the
        fingers close across an object lying at an angle."""
        q0 = {j: self.q[j] for j in self.arm_joints}
        min_z = self.obj("min_z", "min_tool_z")
        path, done = plan_line(self.tool_chain, q0, self.ibvs_joints, self.tool_pose(q0)[:3, 2],
                               distance, self.limits, min_z)
        twist = None
        if self.g("use_wrist_roll") and len(self.axis) >= 5:
            axis, agree = mean_axis(self.axis)
            off = math.degrees(wrap_half(axis - jaw_yaw(self.tool_pose(path[-1]))))
            if agree < 0.9:
                self.get_logger().warn("object direction is not clear -> no wrist roll")
            else:
                twist = plan_twist(self.tool_chain, path[-1], axis, self.limits)
                if twist is None:
                    self.get_logger().info(f"object lies {off:+.0f} deg from the fingers -> no wrist roll")
                else:
                    t = self.tool_pose(twist)
                    got = math.degrees(wrap_half(jaw_yaw(t) - jaw_yaw(self.tool_pose(path[-1]))))
                    self.get_logger().info(f"object lies {off:+.0f} deg from the fingers -> joint4 "
                                           f"{math.degrees(twist['joint4']):+.0f} deg turns them {got:+.0f} deg")
                    if abs(off - got) > 20:
                        self.get_logger().warn("object lies too much across for this arm: grasp may slip")
        if twist is None:
            self.start_path(path, done, self.g("reach_speed"))
            self.set_state(S.REACH)
            return
        # come down along the turned gripper axis, starting ~7 cm above the grasp
        t = self.tool_pose(twist)
        up, length = plan_line(self.tool_chain, twist, self.ibvs_joints, -t[:3, 2], 0.07, self.limits)
        self.twist_down = (up[::-1], length)
        self.twist_pose = [up[-1][j] for j in self.arm_joints]
        self.set_state(S.TWIST)

    def limit_arrays(self, names):
        """Current positions and URDF limits of `names` (None if a limit is unknown)."""
        if not all(n in self.limits for n in names):
            return None, None, None
        return ([self.q[n] for n in names], [self.limits[n][0] for n in names],
                [self.limits[n][1] for n in names])

    def obj(self, key: str, param: str) -> float:
        """Setting of the current object class, else the general parameter."""
        if key in self.over:
            return self.g(param)
        return self.objects.get(self.cls, {}).get(key, self.g(param))

    def place_pose(self):
        """Where to put the current object: place_pose, with its own base angle if it has one."""
        pose = list(self.g("place_pose"))
        pose[0] = self.objects.get(self.cls, {}).get("place_j1", pose[0])
        return pose

    def closing_angle(self) -> float:
        """Gripper angle (rad) for the current object. A listed object without a measured `grip`
        is not squeezed: a wrong angle stalls and burns the small servo."""
        if "grip" in self.over or self.cls not in self.objects:
            return self.g("gripper_closed")
        if "grip" not in self.objects[self.cls]:
            self.get_logger().warn(f"no grip angle for '{self.cls}' in ibvs.yaml -> gripper stays open. "
                                   "Measure it with arm_cli, test with GRIP=<deg>")
            return self.g("gripper_open")
        return math.radians(self.objects[self.cls]["grip"])

    def gripper(self, value: float):
        self.pub_grip.publish(Float64MultiArray(data=[float(value)]))

    # ------------------------------------------------------------------ main loop
    def step(self):
        self.pub_state.publish(String(data=self.state.name))
        if not self.servo_started:
            if self.servo_cli.service_is_ready():
                self.servo_cli.call_async(Trigger.Request())
                self.servo_started = True
                self.get_logger().info("MoveIt Servo start requested")
            return
        if not self.enabled or not self.ready():
            return

        st, t_in = self.state, self.now() - self.state_t
        if self.command_mode and st in (S.SEARCH_GOTO, S.SEARCH_SWEEP) \
                and self.now() - self.find_t0 > self.g("find_notice"):
            self.find_t0 = math.inf
            self.say(f"Chưa thấy: {self.want}, vẫn đang tìm. Nói 'về home' để kết thúc")

        if st in (S.WAIT, S.IDLE):
            if self.enabled and st == S.WAIT:
                self.gripper(self.g("gripper_open"))
                self.set_state(S.SEARCH_GOTO)

        elif st == S.SEARCH_GOTO:
            reached = self.goto_pose(self.g("search_pose"))
            if t_in % 1.0 < 1.0 / self.g("rate"):
                self.get_logger().info(f"SEARCH_GOTO: max joint error {self.pose_err:.3f} rad, "
                                       f"target {'seen' if self.target_fresh() else 'not seen'}")
            # close enough and the object is already in view: start aligning; a joint that
            # cannot quite reach the pose (servo deadband, Servo halt) no longer blocks here
            if self.target_fresh() and (reached or self.pose_err < 0.15):
                self.hold()
                self.set_state(S.ALIGN)
            elif reached or t_in > self.g("goto_timeout"):
                self.hold()
                self.set_state(S.SEARCH_SWEEP)

        elif st == S.SEARCH_SWEEP:
            if self.target_fresh():
                self.hold()
                self.set_state(S.ALIGN)
                return
            goal = list(self.g("search_pose"))
            goal[0] += self.sweep_side * self.g("sweep_amplitude")
            if self.goto_pose(goal, self.g("sweep_speed")):
                self.sweep_side = -self.sweep_side

        elif st == S.ALIGN and t_in < 0.6:
            self.jog_f, self.axis = None, []       # let the arm come to rest first

        elif st in (S.ALIGN, S.APPROACH):
            if not self.target_fresh():
                # YOLO drops the object for a moment (edge of the image, blur): hold still and
                # wait; go back to searching only if it stays lost
                self.stop()
                left = self.depth_left()
                if st == S.APPROACH and left is not None and left < self.g("blind_finish"):
                    # close above the object, it slipped out of the image: finish blind
                    dist = self.g("reach_distance") + max(left, 0.0)
                    self.get_logger().warn(f"target lost {left * 100:.1f} cm above pre-grasp -> "
                                           f"blind reach {dist * 100:.1f} cm")
                    self.start_reach(dist)
                elif self.target is None or self.now() - self.target_t > self.g("lost_hold"):
                    # go back up to the search pose first (no sweeping from down near the table)
                    self.get_logger().warn(f"target lost in {st.name} -> back to the search pose")
                    self.set_state(S.SEARCH_GOTO)
                return
            s, s_star = self.features()
            weights = (1.0, 1.0, 0.0) if st == S.ALIGN else (1.0, 1.0, 1.0)
            jc = self.cam_chain.jacobian(self.q, self.ibvs_joints, frame="tip")
            q, lo, hi = self.limit_arrays(self.ibvs_joints)
            qd, e = ibvs_joint_velocity(s, s_star, jc, self.g("gain"), weights,
                                        self.g("damping"), self.g("max_joint_vel"),
                                        q, lo, hi, self.g("limit_margin"))
            self.jog_f = qd if self.jog_f is None else self.jog_f + self.g("jog_filter") * (qd - self.jog_f)
            self.jog(self.ibvs_joints, self.jog_f)
            self.add_axis_sample()

            centred = abs(e[0]) < self.g("align_tol") and abs(e[1]) < self.g("align_tol")
            if t_in % 1.0 < 1.0 / self.g("rate"):
                self.get_logger().info(f"{st.name}: err x {e[0]:+.3f} y {e[1]:+.3f} depth {e[2]:+.3f} m "
                                       f"(Z {self.depth():.3f}, sonar {(self.range or -1.0):.3f})")
            self.align_count = self.align_count + 1 if centred else 0
            if st == S.ALIGN and self.align_count >= self.g("align_cycles"):
                self.set_state(S.APPROACH)
            elif st == S.APPROACH and centred and abs(e[2]) < self.g("depth_tol"):
                self.stop()
                self.start_reach(self.g("reach_distance"))

        elif st == S.TWIST:
            if self.goto_pose(self.twist_pose):
                self.start_path(*self.twist_down, self.g("reach_speed"))
                self.set_state(S.REACH)

        elif st == S.REACH:
            if self.follow_path():
                self.gripper(self.closing_angle())
                self.set_state(S.GRASP)

        elif st == S.GRASP:
            self.stop()
            if t_in > self.g("gripper_wait"):
                q0 = {j: self.q[j] for j in self.arm_joints}
                self.start_path(*plan_line(self.tool_chain, q0, self.ibvs_joints, [0.0, 0.0, 1.0],
                                           self.g("lift_distance"), self.limits), self.g("lift_speed"))
                self.set_state(S.LIFT)

        elif st == S.LIFT:
            if self.follow_path():
                self.set_state(S.PLACE)

        elif st == S.PLACE:
            if self.goto_pose(self.place_pose()):
                self.gripper(self.g("gripper_open"))
                self.set_state(S.RELEASE)

        elif st == S.RELEASE:
            self.stop()
            if t_in > self.g("gripper_wait"):
                self.target = None
                self.find_t0 = self.now()
                if self.command_mode:
                    self.say(f"Đã đặt xong: {self.want}")
                if self.next_cmd:
                    verb, _, cls = self.next_cmd.partition(" ")
                    self.start_command(verb, cls)
                else:
                    self.set_state(S.SEARCH_GOTO)

        elif st == S.HOME:
            if self.goto_pose([0.0] * len(self.arm_joints)):
                self.finish("Đã về home")


def main():
    # own Ctrl+C handling: ROS must still be up to stop a running trajectory
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = IbvsNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.hold()
        time.sleep(0.2)                            # give the message time to leave
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
