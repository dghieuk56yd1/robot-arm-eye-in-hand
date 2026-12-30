"""IBVS pick-and-place state machine on top of MoveIt Servo (JointJog input).

SEARCH -> ALIGN (centre target) -> APPROACH (IBVS incl. depth) -> REACH (blind move along
tool z) -> GRASP -> LIFT -> PLACE -> RELEASE -> SEARCH
FOLLOW (follow:=true): only keep the object in the middle of the image, e.g. held in a hand.
air:=true: the object hangs or is held in the air, there is no table (arm on a drone). The same states, but how far away
it is shows its size in the picture, and REACH goes forward along the gripper instead of down.
How fast ALIGN, APPROACH and FOLLOW go is decided by a neural network (gain.py), or by the fuzzy rules in speed.py.
"""
import math
import os
import select
import signal
import time
import xml.etree.ElementTree as ET
from collections import deque
from enum import Enum
from pathlib import Path

import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory
from control_msgs.msg import JointJog
from geometry_msgs.msg import Point32, PolygonStamped
from rclpy.duration import Duration
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, JointState, Range
from std_msgs.msg import Float64MultiArray, String
from std_srvs.srv import Trigger
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from vision_msgs.msg import Detection2D

from arm_ibvs.gain import GainLog, GainNet
from arm_ibvs.ibvs import ground_axis, ibvs_joint_velocity, interaction_matrix, mean_axis, parse_objects, turn
from arm_ibvs.jerks import JerkLog
from arm_ibvs.kinematics import Chain
from arm_ibvs.planner import jaw_yaw, plan_line, plan_twist, time_path, wrap_half
from arm_ibvs.predictor import Delay, Predictor, Score
from arm_ibvs.speed import FuzzySpeed, MotionFilter, ServoModel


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
    FOLLOW = 12


JOGGING = (S.ALIGN, S.APPROACH, S.FOLLOW)    # states that move the arm through MoveIt Servo
SEEN = 0.25                                  # s: the arm sees the object if YOLO found it at most this long ago
LEAST = np.array([[16.0], [25.0]])           # deg/s, deg/s^2: the weakest this base ever was. Less in ibvs.yaml is an error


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
        d("damping", 0.03)
        d("speed", 1.0)                        # 1 = as fast as chosen below, 0.6 = everything calmer (never above 1)
        d("gain_net", "gain.npz")              # neural network that chooses the gain, see gain.py; none = off
        # fuzzy rules that choose the gain without the network, see speed.py
        d("near_far", [0.008, 0.034, 0.085])   # m between object and aim: near, middle, far
        d("still_fast", [0.035, 0.09, 0.18])   # m/s of the object: still, moving, moving fast
        d("speed_rules", [0.6, 1.5, 2.1, 2.4, 2.4, 2.7, 2.4, 3.3, 3.6])   # gain (1/s) of the 9 rules
        d("hand_accel", 0.4)                   # m/s^2: how suddenly the object may change its speed
        d("predictor", "predictor.npz")        # neural network that looks ahead, see predictor.py; none = off
        d("look_ahead", 0.06)                  # s: aim at where the object will be after this time
        d("track_log", "")                     # file for the measured movement (follow only), to train the network
        d("max_joint_vel", 0.7)                # rad/s and rad/s^2 per joint, never more than 90 % of what the
        d("jog_acc", [1.2, 1.8, 1.8, 1.8, 1.8])   # servo really reaches (see below)
        d("jog_scale", 2.1)                    # Servo moves the arm at only 1/2.1 of the speed asked for
        d("servo_speed", [45.0, 60.0, 90.0, 120.0, 120.0])    # deg/s and deg/s^2 that J1..J5 really reach, at
        d("servo_accel", [90.0, 240.0, 240.0, 240.0, 240.0])  # most the limits in the ESP32 (config.h, main.cpp)
        d("arm_lag", 0.06)                     # s a servo is behind its signal
        d("reach", [0.10, 0.42])               # m from the base: anything seen nearer / further is ignored
        d("still_radius", 0.008)               # m: only an object that stays within this distance ...
        d("still_time", 1.5)                   # s: ... for this long is grasped (a hand also pauses)
        d("air", False)                        # grasp in the air: no table, how far away an object is shows its size
        d("air_still", 0.02)                   # m: like still_radius, in the air (a drone and a hand always sway a little)
        d("air_up", 0.0)                       # m: grasp an object in the air this much higher
        d("air_reach_speed", 0.10)             # m/s peak of the last, blind way to an object in the air
        d("follow", False)                     # only follow the object, never go down to grasp it
        d("follow_pose", [0.0, -0.2, 1.35, 0.0, 1.4])   # search pose for following: camera higher, sees more
        d("follow_reach", 0.7)                 # m from the base: following looks this far
        d("follow_lost", 1.5)                  # s: following goes on this long to where a lost object went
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
        d("object_size", 0.04)                 # m: longest side of the object, for following
        d("range_max_age", 0.3)
        d("target_timeout", 0.7)
        d("lost_hold", 2.0)
        d("look_time", 3.0)                    # s: then wait this long at the search pose, facing its place
        d("blind_finish", 0.04)
        d("limit_margin", 0.08)
        d("goto_max_vel", 0.5)                 # rad/s peak, search / place moves
        d("goto_max_acc", 0.8)                 # rad/s^2 peak, search / place moves
        d("goto_timeout", 40.0)                # s to reach the search pose before searching anyway
        d("min_tool_z", 0.020)                 # m: REACH never takes the finger tips lower than this
        d("use_wrist_roll", True)              # turn the fingers with joint4 to follow a lying bottle
        # motions
        d("reach_distance", 0.05)              # blind move along tool z after APPROACH
        d("reach_speed", 0.03)
        d("lift_distance", 0.08)
        d("lift_speed", 0.05)
        d("pose_tol", 0.03)
        d("search_pose", [0.0, 0.0, 1.38, 0.0, 0.0])       # air: the camera looks forward
        d("table_pose", [0.0, 0.0, 1.38, 0.0, 1.45])       # not air: it looks down at the table
        d("place_pose", [-1.339, 0.639, 0.827, 0.0, 1.346])
        d("sweep", False)                      # nothing seen at the search pose: turn the base to and fro, or wait
        d("sweep_amplitude", 1.2)
        d("sweep_speed", 0.3)
        d("gripper_open", 0.0)
        d("gripper_closed", 1.0)
        d("objects", [""])                     # per class: "bottle height=0.02 grip=57 min_z=.. back=.. right=.."
        d("overrides", [""])                   # names set on the command line: win over the table
        d("gripper_wait", 1.0)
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
        self.new_cls = 0                       # pictures in a row that showed another class
        self.arm_joints = list(g("arm_joints"))
        self.ibvs_joints = [j for j in self.arm_joints if j not in g("locked_joints")]
        # A servo that cannot keep up is elsewhere than the program thinks: a still object then seems to run, and the
        # arm swings to and fro after its own movement. So never ask for more than the servo surely has
        servo = np.array([g("servo_speed"), g("servo_accel")])
        if (servo < LEAST).any():
            self.get_logger().error(f"ibvs.yaml ghi đế chỉ quay {servo[0, 0]:.0f} độ/giây, tăng tốc {servo[1, 0]:.0f} độ/giây²: "
                                    f"số đo sai, tạm dùng {LEAST[0, 0]:.0f} và {LEAST[1, 0]:.0f}. Chạy lại ./scripts/test_base.sh")
        sure = 0.9 * np.maximum(servo, LEAST)
        used = [j in self.ibvs_joints for j in self.arm_joints]
        self.max_vel = np.minimum(g("max_joint_vel"), np.radians(sure[0]))[used]
        self.jog_acc = np.minimum(g("jog_acc"), np.radians(sure[1]))[used]
        self.follow = bool(g("follow"))
        self.air = bool(g("air")) and not self.follow
        self.hand = self.follow or self.air    # the object may be at any height, not only on the table
        self.speed = float(np.clip(g("speed"), 0.2, 1.0))
        if g("speed") > 1.0:
            self.get_logger().warn("speed above 1 is not used: 1 is already as fast as the servos can")
        self.fuzzy = FuzzySpeed(g("near_far"), g("still_fast"), g("speed_rules"))
        # where the object is on the table and how fast it moves
        self.track = MotionFilter(g("hand_accel"), still_radius=g("air_still" if self.air else "still_radius"),
                                  net=self.load_net("predictor", Predictor, "looks ahead", "the Kalman filter alone"))
        self.gain_net = self.load_net("gain_net", GainNet, "chooses the gain", "the fuzzy rules")
        self.gain, self.distance, self.gain_t = math.nan, math.nan, -1e9     # of the last step
        self.gains = GainLog()
        self.score = Score()                   # network against Kalman filter, measured on the real arm
        self.delay = Delay()                   # how old the pictures are, from their time stamps
        self.q = {}
        self.servos = ServoModel(*sure)
        self.q_hist = deque(maxlen=400)        # (time, real joint positions) of the last 2 s
        self.q_img = {}                        # joint positions when the last picture was taken
        self.cam_chain = None
        self.tool_chain = None
        self.cam_fix = np.eye(3)               # see camera_tilt()
        self.shoulder, self.arm_length = np.zeros(3), math.inf      # joint2, and how far the fingers get from it
        self.fx = self.fy = None
        self.cx = self.cy = None
        self.width, self.height_px = 640, 480  # size of the picture
        self.target = None
        self.target_t = -1e9
        self.held, self.held_z = None, 0.0     # m: distance from the camera, height of an object in a hand
        self.held_at = None                    # ... and its place (base frame)
        self.sides = np.ones(2)                # width and height of its box, as parts of the longer one
        self.range = None
        self.range_t = -1e9

        self.jerks = JerkLog(self.now())       # why the arm jerks: the user presses Enter when it does
        self.keyboard = True
        self.was_fresh = False
        self.state = S.WAIT
        self.state_t = self.now()
        self.align_count = 0
        self.resting = False                   # close enough to an object that lies still
        self.near_t = 0.0                      # since then the arm has been nearly there
        self.path, self.path_goal = [], None
        self.axis, self.axis_t = [], -1.0      # directions of the object on the table
        self.twist_down = self.twist_pose = None
        self.qd_now = np.zeros(len(self.ibvs_joints))      # rad/s the arm is told to move at
        self.servo_started = False
        self.pose_err = 0.0
        self.qd = {}
        self.goal, self.goal_end = None, 0.0   # running trajectory
        self.last_jog = -1e9
        self.jogging = False
        self.sweep_side = 1.0
        self.sweeps = 0                        # how often the base has swept in this search
        self.home = list(g("follow_pose" if self.follow else "search_pose" if self.air else "table_pose"))   # where it looks for objects
        self.look = self.home[0]               # base angle to search at: where the object was last
        self.strikes = 0                       # see check_alone()
        self.limits = {}
        self.range_hist = []
        self.enabled = bool(g("auto_start"))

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
        self.pub_marks = self.create_publisher(PolygonStamped, "/ibvs/marks", 1)
        self.pub_info = self.create_publisher(String, "/ibvs/info", 1)
        self.track_log = open(g("track_log"), "w") if self.follow and g("track_log") else None
        if self.track_log:
            self.track_log.write("timestamp_s,x_m,y_m,delay_s,distance_m,gain\n")
        self.servo_cli = self.create_client(Trigger, g("start_servo_service"))
        self.create_service(Trigger, "~/start", self.srv_start)
        self.create_service(Trigger, "~/stop", self.srv_stop)

        self.create_timer(1.0 / g("rate"), self.step)
        self.create_timer(1.0, self.check_alone)
        self.get_logger().info("IBVS node up, waiting for robot_description / joint_states")
        self.get_logger().info("Thấy tay GIẬT thì bấm Enter. Ctrl+C để dừng và xem vì sao giật")

    def load_net(self, param, kind, job, instead):
        """A trained neural network, None if it is switched off or missing."""
        name = self.g(param)
        for folder in (Path(__file__).resolve().parent.parent, Path(get_package_share_directory("arm_ibvs"))):
            if (folder / "config" / name).is_file():
                self.get_logger().info(f"neural network {job}: {name}")
                return kind(str(folder / "config" / name))
        self.get_logger().info(f"no neural network {job}, but {instead}")
        return None

    # ------------------------------------------------------------------ callbacks
    def now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def on_urdf(self, msg: String):
        try:
            self.cam_chain = Chain(msg.data, self.g("base_frame"), self.g("camera_frame"))
            self.tool_chain = Chain(msg.data, self.g("base_frame"), self.g("tool_frame"))
            straight = {j: 0.0 for j in self.arm_joints}
            self.shoulder = Chain(msg.data, self.g("base_frame"), "link2").fk(straight)[:3, 3]
            self.arm_length = float(np.linalg.norm(self.tool_chain.fk(straight)[:3, 3] - self.shoulder))
            if self.hand:
                self.cam_fix = self.camera_tilt(straight)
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
        if all(j in self.q for j in self.arm_joints):
            t = self.now()
            real = self.servos.update(t, [self.q[j] for j in self.arm_joints])
            self.q_hist.append((t, dict(zip(self.arm_joints, real.tolist()))))

    def on_info(self, msg: CameraInfo):
        if msg.k[0] > 0:
            self.fx, self.fy, self.cx, self.cy = msg.k[0], msg.k[4], msg.k[2], msg.k[5]
            self.width, self.height_px = msg.width or 640, msg.height or 480

    def on_target(self, msg: Detection2D):
        # the class is fixed while the arm is grasping / carrying
        if msg.results and self.state in (S.WAIT, S.IDLE, S.SEARCH_GOTO, S.SEARCH_SWEEP, S.ALIGN):
            cls = msg.results[0].hypothesis.class_id
            self.new_cls = self.new_cls + 1 if cls != self.cls else 0
            if self.new_cls and self.now() - self.target_t < 1.0 and self.new_cls < 6:
                return                         # one wrong name in between: do not leave the object for it
            if cls != self.cls:
                if self.cls and self.state == S.ALIGN:
                    self.jerks.event(self.now(), "name")
                self.cls = cls
                self.track.reset()             # other object, other height
                self.target = self.held = self.held_at = None
                self.sides = np.ones(2)
                self.get_logger().info(f"target is '{cls}': {self.objects.get(cls, 'default settings')}")
        if self.ready() and self.locate(msg):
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
        self.enabled = False
        self.stop()
        self.hold()
        self.set_state(S.IDLE)
        res.success = True
        return res

    def locate(self, msg: Detection2D) -> bool:
        """Put the detection on the table with the arm pose at the moment the picture was taken (the
        arm has moved on since) and feed it to the motion filter. False if the arm cannot get there."""
        now, t = self.now(), Time.from_msg(msg.header.stamp).nanoseconds * 1e-9
        if 0.0 <= now - t <= 0.5:
            self.delay.seen.append(now - t)
        else:
            t = now - 0.1                      # camera driver without a usable time stamp
            self.delay.unusable += 1
        self.q_img = self.pose_at(t - self.g("arm_lag"))
        cam = self.camera(self.q_img)
        near, far = self.g("reach")
        x, y, hand = msg.bbox.center.position.x, msg.bbox.center.position.y, math.inf
        if self.hand:
            x, y, hand = self.in_hand(msg.bbox, cam)
            far = self.g("follow_reach")
        ray = cam[:3, :3] @ np.array([(x - self.cx) / self.fx, (y - self.cy) / self.fy, 1.0])
        z = (self.obj("height", "object_height") - cam[2, 3]) / ray[2] if ray[2] < -1e-3 else math.inf
        z = hand if self.air else min(z, hand)     # on the table, or nearer in a hand
        if self.hand and z >= 1.0:
            return False
        if not 0.02 < z < 1.0:
            self.get_logger().warn(f"Thấy '{self.cls}' nhưng nó không nằm trên bàn. Camera có đang nhìn xuống bàn không? "
                                   "Nếu không: xem lại J5 của table_pose trong ibvs.yaml", throttle_duration_sec=3.0)
            return False
        place = cam[:3, 3] + z * ray
        self.held_z, self.held_at, place = float(place[2]), place, place[:2]
        if not near < np.hypot(*place) < far:      # something in the room, not on the table
            self.get_logger().info(f"ignored: '{self.cls}' {np.hypot(*place) * 100:.0f} cm from the base",
                                   throttle_duration_sec=2.0)
            return False
        if self.track_log:
            self.track_log.write(f"{t:.3f},{place[0]:.4f},{place[1]:.4f},{now - t:.3f},"
                                 f"{self.distance:.4f},{self.gain:.2f}\n")
        old, sure = self.track.pos, self.track.sure
        used = self.track.update(t, place)
        if used:
            self.score.see(t, place, self.track)
        if used and sure and np.linalg.norm(self.track.pos - old) > self.track.max_jump:
            self.jerks.event(now, "place")
        return used

    def in_hand(self, box, cam):
        """Centre (px) and depth (m) of an object that a hand holds at any height. How far away it is
        shows its size in the picture; the edge of the picture may cut a part of it off. `cam`: camera pose."""
        size = self.fx * self.obj("size", "object_size")       # px, seen from 1 m
        centre, side = [box.center.position.x, box.center.position.y], np.maximum([box.size_x, box.size_y], 1.0)
        ends = np.array([self.width, self.height_px])
        cut = (centre - side / 2 < 4) | (centre + side / 2 > ends - 4)
        if self.held is None or self.now() - self.target_t > 1.0:
            self.held, self.sides = size / side.max(), np.ones(2)
        elif self.held_at is not None:             # an object at rest comes nearer as the arm does
            self.held = max(float(cam[:3, 2] @ (self.held_at - cam[:3, 3])), 0.03)
        if not cut.any():
            self.sides += 0.2 * (side / side.max() - self.sides)
        if not cut.all():                          # close up the longer side does not fit into the picture
            i = int(np.argmax(np.where(cut, 0.0, side)))
            if not cut.any() or self.sides.min() < 1.0:
                self.held += 0.2 * (size * self.sides[i] / side[i] - self.held)
        self.held = min(self.held, 1.05 * size / side.max())   # so long in the picture: it cannot be further away
        for i in np.flatnonzero(cut):
            hidden = max(size * self.sides[i] / self.held - side[i], 0.0)     # px beyond the edge
            centre[i] += hidden / 2 if centre[i] + side[i] / 2 > ends[i] - 4 else -hidden / 2
        return centre[0], centre[1], self.held

    def camera_tilt(self, q) -> np.ndarray:
        """How the real camera is turned against the one in the URDF (about 16 deg on this arm). From the pre-grasp
        the gripper goes straight forward and gets the object, so there the object is in front of the fingers, and
        its taught place in the picture tells the turn. On the table only its height counts, in the air the camera
        has to know in which direction it looks."""
        ahead = np.linalg.inv(self.cam_chain.fk(q)) @ self.tool_chain.fk(q) @ np.array([0.0, 0.0, self.g("reach_distance"), 1.0])
        off, z = self.g("target_offset_px"), self.g("grasp_depth")
        fx, fy = self.fx or 764.2, self.fy or 764.2      # wrist_camera.yaml, if its message is not there yet
        return turn([off[0] / fx - self.g("grasp_right") / z, off[1] / fy - self.g("grasp_back") / z, 1.0], ahead[:3])

    def camera(self, q) -> np.ndarray:
        """Pose of the camera in the base frame at joint positions `q`."""
        t = self.cam_chain.fk(q)
        t[:3, :3] = t[:3, :3] @ self.cam_fix
        return t

    def too_far(self, more: float = 0.0) -> bool:
        """An object in the air that the arm cannot reach (yet). `more` (m): so much further is still all right."""
        away = float(np.linalg.norm(np.append(self.track.at(self.now()), self.held_z) - self.shoulder))
        if away > self.arm_length + more:
            self.get_logger().info(f"Vật cách khớp vai {away * 100:.0f} cm, tay chỉ với tới {self.arm_length * 100:.0f} cm: "
                                   "đang bám theo, đưa vật lại gần hơn", throttle_duration_sec=2.0)
            return True
        return False

    def ran_off(self) -> bool:
        """The object is lost: did it leave the picture (seen last near its edge and running), or did YOLO miss it?"""
        box = self.target.bbox
        x, y, w, h = box.center.position.x, box.center.position.y, box.size_x / 2, box.size_y / 2
        return self.track.speed > 0.08 and min(x - w, y - h, self.width - x - w, self.height_px - y - h) < 50

    def pose_at(self, t: float) -> dict:
        """Real joint positions at time `t`, between the two nearest /joint_states."""
        before = None
        for after in reversed(self.q_hist):
            if after[0] <= t:
                if before is None:
                    return after[1]
                k = (t - after[0]) / max(before[0] - after[0], 1e-6)
                return {n: v + k * (before[1][n] - v) for n, v in after[1].items()}
            before = after
        return before[1] if before else self.q

    # ------------------------------------------------------------------ helpers
    def set_state(self, s: S):
        if s != self.state:
            self.get_logger().info(f"{self.state.name} -> {s.name}")
        self.state = s
        self.state_t = self.now()
        self.align_count = 0
        self.resting = False
        self.near_t = self.state_t

    def ready(self) -> bool:
        return (self.cam_chain is not None and self.fx is not None
                and all(j in self.q for j in self.arm_joints))

    def target_fresh(self) -> bool:
        limit = self.g("follow_lost") if self.state == S.FOLLOW else self.g("target_timeout")
        return self.target is not None and self.now() - self.target_t < limit

    def base_angle(self, a: float) -> float:
        """`a`, but not too close to the limits of the base."""
        lo, hi = self.limits.get("joint1", (-1.5, 1.5))
        return float(np.clip(a, lo + 0.1, hi - 0.1))

    def moving(self) -> float:
        """How much the object counts as moving, 0..1. One that is to be grasped lies still: what looks like its
        speed is an error of the arm, and running after that makes the arm swing."""
        return self.fuzzy.moving(self.track.speed) if self.hand else 0.0

    def foresight(self) -> float:
        """How much of what the network expects counts for the place to aim at, 0..1. Before grasping all of it, so
        that the arm does not come late when somebody moves the object. But a base that is weaker than servo_speed
        says makes a still object seem to run, and the arm swings to and fro after what the network expects: if it
        has not come to rest after 6 s, it goes on without."""
        if self.hand or not self.track.net:
            return self.moving()
        return float(np.clip((8.0 - (self.now() - self.state_t)) / 2.0, 0.0, 1.0))

    def height(self) -> float:
        """Height of the object's centre above the table."""
        return self.held_z if self.hand else self.obj("height", "object_height")

    def view(self) -> np.ndarray:
        """The object as the camera sees it from the current pose: [x, y, Z], x and y normalized image
        coordinates, Z depth along the optical axis (m).

        depth_source plane (default): from its place on the table and the arm's forward kinematics.
        Smooth and drift-free once the joints are calibrated, and right even between two pictures
        while the arm or the object moves.
        depth_source sonar: Z = median of the last HC-SR04 readings (fallback: bbox size). It looks at
        the table at a slant beside the object and jumped 0.19 -> 1.1 m, which made APPROACH diverge."""
        # where it will be when the arm gets there
        p = self.track.at(self.now() + self.g("look_ahead"), self.foresight())
        cam = self.camera(self.q)
        c = cam[:3, :3].T @ (np.array([p[0], p[1], self.height()]) - cam[:3, 3])
        z = max(float(c[2]), 0.02)
        s = np.array([c[0] / z, c[1] / z, z])
        if self.g("depth_source") == "sonar":
            if self.now() - self.range_t < self.g("range_max_age") and self.range_hist:
                s[2] = float(np.median(self.range_hist))
            else:
                s[2] = self.fx * self.g("object_width_m") / max(self.target.bbox.size_x, 1.0)
        return s

    def show(self, s, goal):
        """For the camera window: where the arm expects the object in the picture and where it wants to have it
        (px), and a line of text."""
        m = PolygonStamped()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = "AI" if self.track.net and (self.hand or self.foresight() > 0.0) else "Kalman"
        m.polygon.points = [Point32(x=float(self.cx + self.fx * p[0]), y=float(self.cy + self.fy * p[1])) for p in (s, goal)]
        self.pub_marks.publish(m)
        self.pub_info.publish(String(data=(
            f"Hệ số do {'AI' if self.gain_net else 'luật mờ'} chọn: {self.gain:.1f}      cách đích "
            f"{self.distance * 100:.1f} cm      vật chạy {self.track.speed * 100:.0f} cm/s"
            + (f"      vật cách camera {self.held * 100:.0f} cm" if self.hand and self.held else "")).replace(".", ",")))

    def choose_gain(self, s, e, distance, v_obj, jc) -> float:
        """Gain (1/s) of the control law for this step. e: error in the image, v_obj: speed of the object (m/s, camera
        frame), jc: camera Jacobian of the joints used"""
        if not self.gain_net:
            return self.fuzzy(distance, self.track.speed)
        if self.now() - self.gain_t > 0.2:         # the arm was at rest
            self.gain_net.reset()
        self.gain_t = self.now()
        metres = np.array([s[2], s[2], 1.0])       # per unit of e
        way = e * metres / max(distance, 1e-6)     # from the aim to the object
        shift = interaction_matrix(*s) @ jc @ self.qd_now * (e != 0.0) * metres     # what the arm's own speed does to e
        return self.gain_net(distance, self.track.speed, float(v_obj @ way), -float(shift @ way),
                             min(max(self.now() - self.track.t, 0.0), 0.6), self.track.jitter,
                             abs(self.qd_now[0]) / self.max_vel[0])

    def goal_view(self) -> np.ndarray:
        """Where the object should be in the image, and at which depth."""
        if self.follow:
            return np.array([0.0, 0.0, self.g("grasp_depth")])
        off = self.g("target_offset_px")
        # image up = away from the base, image right = right seen from the base: moving the gripper
        # back / right moves the object up / left in the image, by shift / Z*
        z_star = self.g("grasp_depth")
        x_star = off[0] / self.fx - self.obj("right", "grasp_right") / z_star
        y_star = off[1] / self.fy - self.obj("back", "grasp_back") / z_star
        if self.air:                               # the same place in front of the fingers: they go forward from there
            y_star += self.g("air_up") / z_star
        return np.array([x_star, y_star, z_star])

    def drive(self, qd):
        """Jog the IBVS joints at `qd` (rad/s), changing the speed no faster than the arm can."""
        change = np.asarray(qd, dtype=float) - self.qd_now
        room = self.speed * self.jog_acc / self.g("rate")
        self.qd_now = self.qd_now + change * min(1.0, float(np.min(room / np.maximum(np.abs(change), 1e-9))))
        q, lo, hi = (np.array(v) for v in self.limit_arrays(self.ibvs_joints))
        if q.ndim:                                 # ever slower towards a joint limit: MoveIt Servo would
            self.qd_now = np.clip(self.qd_now, np.minimum(5.0 * (lo + 0.05 - q), 0.0),   # halt the whole arm
                                  np.maximum(5.0 * (hi - 0.05 - q), 0.0))
        self.jog(self.ibvs_joints, self.qd_now)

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
        """Slow down and stop a jog; call it every step until `jogging` is False. Never send zero jogs
        to an idle Servo: it answers with the position of its LAST jog, which after a trajectory threw
        the base back at full speed."""
        if self.jogging and self.now() - self.last_jog < 0.15:
            self.drive(np.zeros(len(self.ibvs_joints)))
        else:
            self.jogging = False
            self.qd_now = np.zeros(len(self.ibvs_joints))

    def halt(self):
        """Ctrl+C: come to rest softly before the program ends."""
        self.hold()
        while self.jogging:
            self.stop()
            time.sleep(1.0 / self.g("rate"))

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
        if self.pose_err < self.g("pose_tol") and now > self.goal_end and self.behind() < self.g("pose_tol"):
            self.goal = None
            return True
        if now > self.goal_end + 2.0:
            self.goal = None                       # interrupted: send it again
        return False

    def behind(self) -> float:
        """rad that the slowest servo still has to go: a weak base arrives later than told"""
        return float(np.max(np.abs(self.servos.goal - self.servos.pos)))

    def hold(self):
        """Stop a running trajectory softly."""
        if self.goal is not None:
            self.goal = None
            self.send_trajectory([self.q[j] + 0.25 * self.qd.get(j, 0.0) for j in self.arm_joints], 0.5)

    def start_path(self, path, length: float, speed: float):
        """Prepare a smooth move along joint path `path` (see planner.py); run it with follow_path()."""
        self.path = time_path(path, self.arm_joints, length, speed, self.g("goto_max_vel"), even=not self.air)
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
        a = ground_axis(self.cam_chain.fk(self.q_img), (c.position.x - self.cx) / self.fx,
                        (c.position.y - self.cy) / self.fy, c.theta, self.obj("height", "object_height"))
        if a is not None:
            self.axis = (self.axis + [a])[-15:]

    def start_reach(self, distance: float):
        """Plan the way down (in the air: forward): straight along the gripper, or first turned with joint4 so
        that the fingers close across an object lying at an angle."""
        q0 = {j: self.q[j] for j in self.arm_joints}
        min_z = self.obj("min_z", "min_tool_z")
        path, done = plan_line(self.tool_chain, q0, self.ibvs_joints, self.tool_pose(q0)[:3, 2],
                               distance, self.limits, min_z)
        if self.air:
            if done < distance - 0.015:
                self.get_logger().warn(f"Không với tới vật (thiếu {(distance - done) * 100:.0f} cm): đưa vật lại gần hơn")
                self.set_state(S.ALIGN)
                return
            self.start_path(path, done, self.g("air_reach_speed"))
            self.set_state(S.REACH)
            return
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
    def check_alone(self):
        """With a second robot program on this laptop (forgotten window) both report joint positions
        and both get our commands: the arm jumps between the two."""
        if self.count_publishers("/joint_states") < 2:
            self.strikes = 0
            return
        self.strikes += 1                          # a robot program just closed is still listed for ~10 s
        self.get_logger().error("Có 2 chương trình robot đang chạy (cửa sổ khác chưa tắt), "
                                "tay sẽ quay loạn. Tắt bớt một cái.")
        if self.state != S.WAIT or self.strikes > 12:
            raise SystemExit

    def watch_jerks(self):
        """Every step: note how the arm moves and whether the target is there; Enter = the user saw a jerk."""
        now, fresh = self.now(), self.target_fresh()
        looking = self.state in JOGGING or self.state in (S.SEARCH_GOTO, S.SEARCH_SWEEP)
        if self.servos.t is not None:
            self.jerks.step(now, self.servos.pos, self.track.speed,
                            now - self.target_t < SEEN if looking and self.target is not None else None)
        if looking and fresh != self.was_fresh and self.target is not None:
            if fresh:
                self.jerks.event(now, "found")
            else:
                self.jerks.lost(now, self.ran_off() if self.hand else None)
        self.was_fresh = fresh
        if self.keyboard and select.select([0], [], [], 0.0)[0]:
            typed = os.read(0, 1024)
            self.keyboard = bool(typed)            # no terminal: end of file at once
            if typed:
                self.get_logger().info(self.jerks.key(now))

    def step(self):
        self.pub_state.publish(String(data=self.state.name))
        self.watch_jerks()
        if not self.servo_started:
            if self.servo_cli.service_is_ready():
                self.servo_cli.call_async(Trigger.Request())
                self.servo_started = True
                self.get_logger().info("MoveIt Servo start requested")
            return
        if self.state not in JOGGING:
            self.stop()                            # let a jog run out softly
        if not self.enabled or not self.ready() or (self.state == S.WAIT and self.strikes):
            return

        st, t_in = self.state, self.now() - self.state_t

        if st in (S.WAIT, S.IDLE):
            if self.enabled and st == S.WAIT:
                self.gripper(self.g("gripper_open"))
                self.set_state(S.SEARCH_GOTO)

        elif st == S.SEARCH_GOTO:
            reached = self.goto_pose([self.look] + self.home[1:])
            if t_in % 1.0 < 1.0 / self.g("rate"):
                self.get_logger().info(f"SEARCH_GOTO: max joint error {self.pose_err:.3f} rad, "
                                       f"target {'seen' if self.target_fresh() else 'not seen'}")
            # close enough and the object is already in view: start aligning; a joint that
            # cannot quite reach the pose (servo deadband, Servo halt) no longer blocks here
            near = self.pose_err < 0.15 and self.behind() < 0.15
            if self.target_fresh() and self.track.sure and (reached or near or self.follow):
                self.hold()
                self.set_state(S.FOLLOW if self.follow else S.ALIGN)
            elif reached or t_in > self.g("goto_timeout"):
                self.hold()
                self.sweeps = 0
                self.set_state(S.SEARCH_SWEEP)

        elif st == S.SEARCH_SWEEP:
            if self.target_fresh() and self.track.sure:
                self.hold()
                self.set_state(S.FOLLOW if self.follow else S.ALIGN)
                return
            if not self.g("sweep"):
                return                             # wait at the search pose until an object lies in the picture
            hurry = 2.0 if self.follow else 1.0    # a hand does not wait
            if self.target is not None and not self.sweeps and t_in < self.g("look_time") / hurry:
                return                             # YOLO often finds it again in a moment
            # close to where it was last seen, then wider, then the whole table
            if self.sweeps == 4:
                self.look = self.home[0]
            wide = min(0.3 * (1 + self.sweeps), self.g("sweep_amplitude"))
            goal = [self.base_angle(self.look + self.sweep_side * wide)] + self.home[1:]
            if self.goto_pose(goal, min(self.g("sweep_speed") * hurry, self.max_vel[0])):
                self.sweep_side = -self.sweep_side
                self.sweeps += 1

        elif st in (S.ALIGN, S.FOLLOW) and t_in < 0.6:
            self.axis = []                         # let the arm come to rest first

        elif st in JOGGING:
            goal = self.goal_view()
            if not self.target_fresh():
                # YOLO drops the object for a moment (edge of the image, blur): stop and wait;
                # go back to searching only if it stays lost
                self.stop()
                if self.jogging:
                    return                         # still slowing down
                left = self.view()[2] - goal[2] if self.target is not None else math.inf
                if st == S.APPROACH and left < self.g("blind_finish"):
                    # close above the object, it slipped out of the image: finish blind
                    dist = self.g("reach_distance") + max(left, 0.0)
                    self.get_logger().warn(f"target lost {left * 100:.1f} cm above pre-grasp -> "
                                           f"blind reach {dist * 100:.1f} cm")
                    self.start_reach(dist)
                elif self.target is None or self.now() - self.target_t > self.g("lost_hold"):
                    # go back up to the search pose first (no sweeping from down near the table),
                    # with sweep: facing where it was
                    if self.target is not None and self.g("sweep"):
                        x, y = self.track.at(self.now())
                        self.look = self.base_angle(math.atan2(y, x))
                        self.sweep_side = 1.0 if x * self.track.vel[1] > y * self.track.vel[0] else -1.0
                    self.get_logger().warn(f"target lost in {st.name} -> back to the search pose")
                    self.set_state(S.SEARCH_GOTO)
                return
            s = self.view()
            if self.now() - self.target_t < SEEN:  # else it is not the delay, but how long YOLO misses the object
                self.delay.told.append(self.now() - self.track.t)
            weights = (1.0, 1.0, 1.0) if st == S.APPROACH else (1.0, 1.0, 0.0)
            if self.air and st == S.ALIGN:         # keep off: any closer it does not fit into the picture, and the fingers
                weights = (1.0, 1.0, float(np.clip((goal[2] + 0.02 - s[2]) / 0.02, 0.0, 1.0)))    # touch the hand
                goal[2] = max(goal[2], s[2])
            # far away or running object -> fast, near and still -> calm
            e = (s - goal) * weights
            distance = float(np.linalg.norm([e[0] * s[2], e[1] * s[2], e[2]]))
            v_table = np.append(self.track.velocity(self.now() + self.g("look_ahead"), self.moving()), 0.0)
            v_obj = self.camera(self.q)[:3, :3].T @ v_table
            posture = None
            if st == S.FOLLOW or self.air:         # stay near follow_pose, only the base turns freely
                rest = dict(zip(self.arm_joints, self.home))
                posture = [0.0 if j == "joint1" else rest[j] - self.q[j] for j in self.ibvs_joints]
            jc = self.cam_chain.jacobian(self.q, self.ibvs_joints, frame="tip")
            jc = np.vstack([self.cam_fix.T @ jc[:3], self.cam_fix.T @ jc[3:]])
            self.distance, self.gain = distance, self.choose_gain(s, e, distance, v_obj, jc)
            self.gains.see(self.gain, distance, self.track.speed)
            self.show(s, goal)
            q, lo, hi = self.limit_arrays(self.ibvs_joints)
            qd, e = ibvs_joint_velocity(s, goal, jc, self.speed * self.gain, weights, self.g("damping"),
                                        self.speed * self.max_vel, q, lo, hi,
                                        self.g("limit_margin"), v_obj, posture)
            still = self.track.still_for(self.now())
            # A base with friction creeps and jumps: sent on to the last millimetre, it never comes to rest. So follow
            # to 1 cm only, and before grasping be content with more and more if it takes longer than 4 s
            if distance > 0.04:
                self.near_t = self.now()
            tol = self.g("align_tol") * float(np.clip(self.now() - self.near_t - 3.0, 1.0, 2.5))
            centred = max(abs(e[0]), abs(e[1])) < tol
            if st == S.FOLLOW:
                self.resting = still > 0.7 and distance < (0.02 if self.resting else 0.01)
            else:
                self.resting = (centred and tol > self.g("align_tol") and self.track.speed < 0.05
                                and (st == S.ALIGN or abs(e[2]) < self.g("depth_tol")))
            self.drive(np.zeros(len(qd)) if self.resting else qd)
            if not self.air:
                self.add_axis_sample()

            centred = centred and still > self.g("still_time")
            if t_in % 1.0 < 1.0 / self.g("rate"):
                self.get_logger().info(f"{st.name}: {distance * 100:.1f} cm to go, object moves "
                                       f"{self.track.speed * 100:.0f} cm/s -> gain {self.gain:.1f} (err x {e[0]:+.3f} "
                                       f"y {e[1]:+.3f} depth {e[2]:+.3f} m, Z {s[2]:.3f})")
            self.align_count = self.align_count + 1 if centred else 0
            if st == S.ALIGN and self.align_count >= self.g("align_cycles"):
                if not (self.air and self.too_far()):
                    self.set_state(S.APPROACH)
            elif st == S.APPROACH and self.air and self.too_far(0.02):
                self.set_state(S.ALIGN)            # taken away again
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
                way = -self.tool_pose(q0)[:3, 2] if self.air else [0.0, 0.0, 1.0]      # back, or up from the table
                self.start_path(*plan_line(self.tool_chain, q0, self.ibvs_joints, way,
                                           self.g("lift_distance"), self.limits), self.g("lift_speed"))
                self.set_state(S.LIFT)

        elif st == S.LIFT:
            if self.follow_path():
                self.set_state(S.PLACE)

        elif st == S.PLACE:
            if self.goto_pose(self.place_pose()):
                self.set_state(S.RELEASE)

        elif st == S.RELEASE:
            self.stop()
            if t_in > 0.5:                         # a weak base still turns the last few degrees until then
                self.gripper(self.g("gripper_open"))
            if t_in > 0.5 + self.g("gripper_wait"):
                self.target = None
                self.look = self.home[0]
                self.set_state(S.SEARCH_GOTO)


def main():
    # own Ctrl+C handling: ROS must still be up to stop a running trajectory. A flag, because Python drops a
    # KeyboardInterrupt that comes while it deletes something: the arm just went on
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node, runner, ctrl_c = IbvsNode(), SingleThreadedExecutor(), []
    signal.signal(signal.SIGINT, lambda *_: ctrl_c.append(True))
    runner.add_node(node)
    try:
        while not ctrl_c:
            runner.spin_once(timeout_sec=0.1)
    except SystemExit:
        pass
    node.halt()
    time.sleep(0.2)                                # give the message time to leave
    lines = (node.delay.summary(node.g("look_ahead")), node.score.summary(),
             node.gains.summary("mạng AI" if node.gain_net else "luật mờ"), node.jerks.summary())
    print("\n".join(x for x in lines if x), flush=True)
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
