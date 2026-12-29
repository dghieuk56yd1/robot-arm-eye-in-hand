"""Real time: turns the servo pulses of the ESP32 program into the pose of the arm and shows the camera a bottle on the table. world.py <out>"""
import os, sys, math, time, socket, collections, re
import numpy as np, rclpy
sys.path.insert(0, ''+__import__('os').environ['REPO_']+'/tools')
from rclpy.node import Node
from rclpy.time import Time
from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy
from sensor_msgs.msg import CameraInfo
from std_msgs.msg import String
from vision_msgs.msg import Detection2D, ObjectHypothesisWithPose
from arm_ibvs import ibvs_node as M
J = ['joint1', 'joint2', 'joint3', 'joint4', 'joint5']; F, CX, CY = 764.2, 319.5, 239.5; W = .08 * .8
ROW = re.compile(r"^\s*\{\s*(\d+),\s*(-?[\d.]+)f,\s*(-?[\d.]+)f,\s*(-?[\d.]+)f,\s*(-?[\d.]+)f,\s*(\d+),\s*(\d+),", re.M)
rows = [[float(x) for x in m] for m in ROW.findall(open(''+__import__('os').environ['REPO_']+'/firmware/esp32_arm_controller/include/config.h').read())]; PIN = {int(r[0]): i for i, r in enumerate(rows)}
us = np.full(6, np.nan); mon = socket.socket(socket.AF_INET, socket.SOCK_DGRAM); mon.bind(('127.0.0.1', 5005)); mon.setblocking(False)
rclpy.init(); n = Node('world'); box = {}
class Holder(M.IbvsNode):
    def __init__(s): pass
latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL); n.create_subscription(String, '/robot_description', lambda m: box.setdefault('urdf', m.data), latched)
while 'urdf' not in box: rclpy.spin_once(n, timeout_sec=.1)
cls = [getattr(M, k) for k in dir(M) if 'hain' in k and isinstance(getattr(M, k), type)][0]; cam = cls(box['urdf'], 'base_link', sys.argv[2]); tool = cls(box['urdf'], 'base_link', sys.argv[3])
info = n.create_publisher(CameraInfo, '/camera/camera_info', qos_profile_sensor_data); pub = n.create_publisher(Detection2D, '/vision/target', 10); state = ['', 0.]; log = open(sys.argv[1], 'w'); rng = np.random.default_rng(1)
g_ = .25; p = np.array([.304 * math.cos(g_), .304 * math.sin(g_), .02])
def tl():
    t = tool.fk(dict(zip(J, real[:5])))[:3, 3]; a = math.atan2(t[1], t[0]); r = math.hypot(t[0], t[1]); return round(1000 * r * (a - g_)), round(1000 * (r - .304)), round(1000 * t[2])
def on_state(m):
    if m.data != state[0]: log.write('%.2f %s tool beside/out/height mm %s\n' % (time.time(), m.data, tl())); log.flush(); state[0] = m.data
n.create_subscription(String, '/ibvs/state', on_state, 20); real = None; q = collections.deque(); last = time.time(); cam_t = last; it = 0; fast = collections.deque(maxlen=4000); prev = None
while rclpy.ok():
    try:
        while True: a, b = mon.recv(60).split(); us[PIN[int(a)]] = float(b)
    except BlockingIOError: pass
    now = time.time(); rclpy.spin_once(n, timeout_sec=.002)
    if np.isnan(us).any(): last = now; continue
    ang = np.array([math.radians(((u - r[5]) * 180 / (r[6] - r[5]) - r[1]) * r[2]) for u, r in zip(us, rows)])
    if real is None: real = ang.copy()
    real = real + (ang - real) * min(1., (now - last) / .05); last = now
    if now - it > 1: it = now; m = CameraInfo(); m.width, m.height = 640, 480; m.k = [F, 0., CX, 0., F, CY, 0., 0., 1.]; info.publish(m)
    if now >= cam_t:
        cam_t = max(cam_t + 1 / float(os.environ.get('CAMFPS', 18.5)), now - .05); R = cam.fk(dict(zip(J, real[:5]))); pc = R[:3, :3].T @ (p - R[:3, 3]); log.write('%.2f . %.2f %.2f %.2f\n' % (now, math.degrees(real[0]), math.degrees(real[1]), math.degrees(real[2])))
        if pc[2] > .05:
            u, v, w = CX + F * pc[0] / pc[2], CY + F * pc[1] / pc[2], W * F / pc[2]; b = np.array([max(u - w / 2, 0), max(v - w / 2, 0), min(u + w / 2, 639), min(v + w / 2, 479)])
            log.write('%.2f SPOT %.0f %.0f %.0f %d mm %s\n' % (now, u, v, w, b[2] - b[0] > .3 * w and b[3] - b[1] > .3 * w, state[0]))
            if b[2] - b[0] > .3 * w and b[3] - b[1] > .3 * w:
                b = b + rng.normal(0, 1.5, 4); d = Detection2D(); d.header.stamp = Time(nanoseconds=int(now * 1e9)).to_msg(); d.id = '1'; d.bbox.center.position.x = float(b[0] + b[2]) / 2; d.bbox.center.position.y = float(b[1] + b[3]) / 2; d.bbox.size_x = float(b[2] - b[0]); d.bbox.size_y = float(b[3] - b[1]); d.bbox.center.theta = float('nan')
                h = ObjectHypothesisWithPose(); h.hypothesis.class_id = 'bottle'; h.hypothesis.score = .9; d.results.append(h); lag = float(os.environ.get('PICDELAY', 0)) + rng.exponential(float(os.environ.get('PICJITTER', 1e-9)))
                if os.environ.get('PICGAP') and now % 6 < float(os.environ['PICGAP']): continue
                if rng.random() < float(os.environ.get('PICLOSS', 0)): continue
                due = now + .06 + rng.uniform(-.005, .02) + lag; q.append((max(due, q[-1][0]) if q else due, d))
    while q and q[0][0] <= now: pub.publish(q.popleft()[1])
