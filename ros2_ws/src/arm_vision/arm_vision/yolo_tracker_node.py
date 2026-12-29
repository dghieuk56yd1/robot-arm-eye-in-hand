"""YOLO + ByteTrack on the wrist camera.

Publishes:
  /vision/target        vision_msgs/Detection2D       locked target (id = ByteTrack id)
  /vision/detections    vision_msgs/Detection2DArray  all tracked objects
  /vision/debug_image/compressed  sensor_msgs/CompressedImage  annotated frame (JPEG)
Service:
  ~/reset_lock          std_srvs/Trigger              drop the current target
"""
import math
import os
import platform
import time

import cv2
import numpy as np
import rclpy
import yaml
from cv_bridge import CvBridge
from geometry_msgs.msg import PolygonStamped
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import CompressedImage, Image
from std_msgs.msg import String
from std_srvs.srv import Trigger
from vision_msgs.msg import Detection2D, Detection2DArray, ObjectHypothesisWithPose

from arm_vision.legend import BLUE, GREEN, RED, WHITE, YELLOW, Legend
from arm_vision.picture_clock import PictureClock
from arm_vision.shape import long_axis
from arm_vision.target_selector import ClassVote, TargetSelector, Track, inside_ignored


MAX_AXIS_TIME = 0.15   # s; a slower outline model (no GPU) is switched off


class YoloTrackerNode(Node):
    def __init__(self):
        super().__init__("yolo_tracker")
        p = self.declare_parameter
        p("image_topic", "/camera/image_raw/compressed")
        p("model", "yolov8n.pt")
        p("device", "cpu")
        p("imgsz", 640)
        p("convert_only", False)  # make the model for this CPU (see load_model), then quit
        p("conf", 0.4)
        p("iou", 0.5)
        p("tracker", "bytetrack.yaml")
        p("target_classes", [""])
        p("axis_model", "")       # "mobile_sam.pt": measure the direction the target lies in
        p("axis_rate", 5.0)       # Hz
        p("lost_timeout", 1.0)
        p("ignore_boxes", [0.0])   # px areas x1,y1,x2,y2,... showing the robot itself
        p("publish_debug_image", True)
        p("draw_all", False)   # debug image: also draw classes the arm will not grasp (grey)
        gp = lambda n: self.get_parameter(n).value  # noqa: E731

        from ultralytics import YOLO  # heavy import, keep it local

        self.device = gp("device")
        if self.device == "auto":
            import torch
            self.device = "0" if torch.cuda.is_available() else "cpu"
        self.get_logger().info(f"running on {'GPU' if self.device != 'cpu' else 'CPU (slower)'}")
        self.model = self.load_model(YOLO, gp("model"))
        if gp("convert_only"):
            raise SystemExit
        # tracker: a bare file name found in this package's config/ (e.g. bytetrack_arm.yaml)
        # is used from there; otherwise ultralytics looks it up itself (bytetrack.yaml)
        self.tracker = gp("tracker")
        if not os.path.isabs(self.tracker):
            from ament_index_python.packages import get_package_share_directory
            cand = os.path.join(get_package_share_directory("arm_vision"), "config", self.tracker)
            if os.path.exists(cand):
                self.tracker = cand
        self.get_logger().info(f"tracker: {self.tracker}")
        names = self.model.names  # {id: name}
        wanted = [c for c in gp("target_classes") if c]
        unknown = [c for c in wanted if c not in names.values()]
        if unknown:
            self.get_logger().warn(f"Classes not in model: {unknown}")
        # detect/track everything (so the debug view shows what YOLO sees), lock only on `wanted`
        self.wanted = set(wanted)

        self.bridge = CvBridge()
        self.selector = None
        self.lost_timeout = gp("lost_timeout")
        self.ignore = [float(v) for v in gp("ignore_boxes")]
        self.debug = gp("publish_debug_image")
        self.draw_all = gp("draw_all")

        self.latest = None        # newest image; older ones are dropped (no queueing lag)
        self.clock = PictureClock()
        self.n_frames = 0
        self.t_infer = 0.0
        self.t_last_log = self.get_clock().now().nanoseconds * 1e-9

        self.pub_target = self.create_publisher(Detection2D, "/vision/target", 10)
        self.pub_dets = self.create_publisher(Detection2DArray, "/vision/detections", 10)
        self.pub_dbg = self.create_publisher(CompressedImage, "/vision/debug_image/compressed", 1)
        topic = gp("image_topic")
        self.compressed = topic.endswith("/compressed")
        # Only the newest picture waits. With a longer queue a computer without a GPU always worked on the
        # oldest one in it, 0.13 s behind, and the arrival times were as much too late for PictureClock.
        self.create_subscription(CompressedImage if self.compressed else Image, topic, self.on_image,
                                 QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
        # only for the debug image: where the arm expects the object, where it wants to have it, a line of text
        self.legend, self.who = Legend(), "AI"
        self.guess = self.aim = None
        self.info, self.info_t = "", -1e9
        self.create_subscription(PolygonStamped, "/ibvs/marks", self.on_marks, 1)
        self.create_subscription(String, "/ibvs/info", self.on_info, 1)
        # direction of a lying bottle: MobileSAM outlines the object inside the YOLO box
        self.sam = None
        self.axis_period = 1.0 / max(gp("axis_rate"), 0.1)
        self.axis_t = -1e9
        self.last_axis = math.nan                  # only for the debug image
        if gp("axis_model"):
            try:
                from ultralytics import SAM
                self.sam = SAM(gp("axis_model"))
                blank, box = np.zeros((480, 640, 3), np.uint8), [200, 150, 400, 300]
                self.outline(blank, box)   # load now, not mid-grasp
                t0 = time.perf_counter()
                self.outline(blank, box)
                dt = time.perf_counter() - t0
                if dt > MAX_AXIS_TIME:     # it would stall the tracking
                    self.sam = None
                    self.get_logger().warn(f"axis model too slow here ({dt * 1e3:.0f} ms), no wrist roll: "
                                           "lay the bottle straight")
            except Exception as exc:  # noqa: BLE001 - the arm works without it (no wrist roll)
                self.sam = None
                self.get_logger().warn(f"axis model not available, no wrist roll: {exc}")
        self.create_timer(0.005, self.process)
        self.create_service(Trigger, "~/reset_lock", self.on_reset)
        # YOLO may flip bottle <-> vase or orange <-> sports ball on one track: vote per track
        self.votes = ClassVote(self.wanted)
        self._dup_timer = self.create_timer(2.0, self.check_duplicate)
        self.get_logger().info(f"YOLO model {gp('model')} ready, classes={wanted or 'all'}")

    def load_model(self, yolo, path):
        """On a CPU use the OpenVINO version of the model (NCNN on a Raspberry Pi), made once next to the .pt.
        It is 2-3x faster."""
        if self.device == "cpu" and path.endswith(".pt"):
            imgsz = self.get_parameter("imgsz").value
            kind, size = "openvino", [imgsz, imgsz]
            if platform.machine() == "aarch64":
                kind, size = "ncnn", [math.ceil(imgsz * 480 / 640 / 32) * 32, imgsz]   # only the camera's 4:3
            try:
                __import__(kind)
                fast = f"{path[:-3]}_{kind}_model"
                made = os.path.join(fast, "metadata.yaml")
                if not os.path.exists(made) or os.path.exists(path) and os.path.getmtime(path) > os.path.getmtime(made) \
                        or yaml.safe_load(open(made)).get("imgsz") != size:
                    self.get_logger().info(f"new model on this CPU: converting it to {kind}")
                    yolo(path).export(format=kind, imgsz=size)
                model = yolo(fast, task="detect")
                model.predict(np.zeros((480, 640, 3), np.uint8), device="cpu", verbose=False, imgsz=size)
                t0 = time.perf_counter()
                for _ in range(3):
                    model.predict(np.zeros((480, 640, 3), np.uint8), device="cpu", verbose=False, imgsz=size)
                self.get_logger().info(f"using {kind}, {(time.perf_counter() - t0) / 3 * 1e3:.0f} ms per picture")
                return model
            except Exception as exc:  # noqa: BLE001 - plain PyTorch still works
                self.get_logger().warn(f"{kind} not used: {exc}")
        return yolo(path)

    def check_duplicate(self):
        self._dup_timer.cancel()
        n = self.count_publishers("/vision/target")
        if n > 1:
            self.get_logger().error(
                f"{n} publishers on /vision/target: another yolo_tracker is running. "
                "Stop the other ./scripts/vision.sh, IDs and the arm control get mixed up.")

    def on_reset(self, _req, res):
        if self.selector:
            self.selector.reset()
        res.success = True
        res.message = "target lock cleared"
        return res

    def outline(self, frame, box):
        """Outline (Nx2 px) of the object inside `box` (x1, y1, x2, y2), empty if none."""
        r = self.sam.predict(frame, bboxes=[box], imgsz=512, verbose=False,
                             device=self.device)[0]
        if r.masks is None or not len(r.masks.xy):
            return []
        return max(r.masks.xy, key=len)

    def measure_axis(self, frame, target, now):
        """Set target.axis (stays nan between measurements and for round objects)."""
        if self.sam is None or now - self.axis_t < self.axis_period:
            return
        self.axis_t = now
        box = [target.cx - target.w / 2, target.cy - target.h / 2,
               target.cx + target.w / 2, target.cy + target.h / 2]
        target.axis = self.last_axis = long_axis(self.outline(frame, box))

    def on_image(self, msg):
        taken = self.clock(Time.from_msg(msg.header.stamp).nanoseconds * 1e-9,
                           self.get_clock().now().nanoseconds * 1e-9)
        msg.header.stamp = Time(nanoseconds=int(taken * 1e9)).to_msg()
        self.latest = msg

    def process(self):
        msg, self.latest = self.latest, None
        if msg is None:
            return
        t0 = time.perf_counter()
        if self.compressed:
            frame = cv2.imdecode(np.frombuffer(msg.data, np.uint8), cv2.IMREAD_COLOR)
            if frame is None:
                return  # corrupt JPEG
        else:
            frame = self.bridge.imgmsg_to_cv2(msg, "bgr8")
        h, w = frame.shape[:2]
        if self.selector is None:
            self.selector = TargetSelector(w, h, self.lost_timeout)

        res = self.model.track(
            frame, persist=True, tracker=self.tracker,
            conf=self.get_parameter("conf").value, iou=self.get_parameter("iou").value,
            imgsz=self.get_parameter("imgsz").value, device=self.device,
            verbose=False)[0]

        tracks = []
        boxes = res.boxes
        if boxes is not None and boxes.id is not None:
            for xywh, tid, c, cls in zip(boxes.xywh.tolist(), boxes.id.int().tolist(),
                                         boxes.conf.tolist(), boxes.cls.int().tolist()):
                name = self.votes.name(tid, res.names[cls], c)
                track = Track(tid, name, c, *xywh)
                if not inside_ignored(track, self.ignore):
                    tracks.append(track)
            self.votes.forget({t.track_id for t in tracks})

        now = self.get_clock().now().nanoseconds * 1e-9
        lockable = [t for t in tracks if not self.wanted or t.cls_name in self.wanted]
        target = self.selector.update(lockable, now)
        if target is not None:
            self.measure_axis(frame, target, now)

        arr = Detection2DArray(header=msg.header)
        for t in tracks:
            arr.detections.append(self._to_msg(t, msg.header))
        self.pub_dets.publish(arr)
        if target is not None:
            self.pub_target.publish(self._to_msg(target, msg.header))

        if self.debug:
            self._publish_debug(frame, tracks, target, msg.header)

        self.n_frames += 1
        self.t_infer += time.perf_counter() - t0
        if now - self.t_last_log > 3.0:
            fps = self.n_frames / (now - self.t_last_log)
            self.get_logger().info(
                f"{fps:.1f} FPS, {1000 * self.t_infer / max(self.n_frames, 1):.0f} ms/frame, "
                f"{len(tracks)} objects: {sorted({t.cls_name for t in tracks})}, "
                f"target={target.cls_name + '#' + str(target.track_id) if target else None}")
            self.n_frames, self.t_infer, self.t_last_log = 0, 0.0, now

    def on_marks(self, msg: PolygonStamped):
        self.guess, self.aim = ((p.x, p.y) for p in msg.polygon.points)
        self.who = msg.header.frame_id

    def on_info(self, msg: String):
        self.info, self.info_t = msg.data, self.get_clock().now().nanoseconds * 1e-9

    @staticmethod
    def _to_msg(t: Track, header) -> Detection2D:
        d = Detection2D(header=header)
        d.id = str(t.track_id)
        d.bbox.center.position.x = float(t.cx)
        d.bbox.center.position.y = float(t.cy)
        d.bbox.center.theta = float(t.axis)
        d.bbox.size_x = float(t.w)
        d.bbox.size_y = float(t.h)
        hyp = ObjectHypothesisWithPose()
        hyp.hypothesis.class_id = t.cls_name
        hyp.hypothesis.score = float(t.conf)
        d.results.append(hyp)
        return d

    def _publish_debug(self, frame, tracks, target, header):
        h, w = frame.shape[:2]
        working = self.aim is not None and self.get_clock().now().nanoseconds * 1e-9 - self.info_t < 0.3
        pixel = lambda p: (int(np.clip(p[0], 0, w)), int(np.clip(p[1], 0, h)))  # noqa: E731
        aim = pixel(self.aim) if working else (w // 2, h // 2)
        cv2.drawMarker(frame, aim, WHITE, cv2.MARKER_CROSS, 20, 1)
        for t in tracks:
            locked = target is not None and t.track_id == target.track_id
            lockable = not self.wanted or t.cls_name in self.wanted
            if not lockable and not self.draw_all:
                continue
            color = RED if locked else (GREEN if lockable else (160, 160, 160))
            p1 = (int(t.cx - t.w / 2), int(t.cy - t.h / 2))
            p2 = (int(t.cx + t.w / 2), int(t.cy + t.h / 2))
            cv2.rectangle(frame, p1, p2, color, 2)
            cv2.putText(frame, f"#{t.track_id} {t.cls_name} {t.conf:.2f}", (p1[0], p1[1] - 5),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, color, 1)
            if locked and self.sam is not None and math.isfinite(self.last_axis):   # direction it lies in
                r = 0.4 * max(t.w, t.h)
                dx, dy = r * math.cos(self.last_axis), r * math.sin(self.last_axis)
                cv2.line(frame, (int(t.cx - dx), int(t.cy - dy)), (int(t.cx + dx), int(t.cy + dy)),
                         BLUE, 2)
            if locked and working:
                there = pixel(self.guess)
                cv2.line(frame, aim, (int(t.cx), int(t.cy)), RED, 1)
                cv2.line(frame, (int(t.cx), int(t.cy)), there, YELLOW, 2)
                cv2.circle(frame, there, 9, YELLOW, 2)
                cv2.putText(frame, self.who, (there[0] + 12, there[1] - 8), cv2.FONT_HERSHEY_SIMPLEX, 0.6, YELLOW, 2)
        frame = self.legend.under(frame, self.who, self.info if working else "")
        ok, jpg = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, 80])
        if ok:
            self.pub_dbg.publish(CompressedImage(header=header, format="jpeg", data=jpg.tobytes()))


def main():
    rclpy.init()
    node = YoloTrackerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
