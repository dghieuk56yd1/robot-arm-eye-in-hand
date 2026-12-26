"""Take training pictures with the wrist camera and draw the boxes in the same window.

SPACE freezes the picture (YOLO suggests boxes), drag with the mouse to draw one, 1/2/3 names it.
Saves dataset/images/*.jpg and dataset/labels/*.txt (YOLO format).
"""
import os
import time

import cv2
import numpy as np

# same names as the stock model, so either model works with the rest of the robot
CLASSES = ["bottle", "orange", "sports ball"]
SHOW = ["chai", "cam", "bong"]
COLORS = [(0, 200, 255), (0, 128, 255), (255, 160, 0)]
MIN_SIDE = 8


def to_yolo(boxes, w, h):
    """[(class, x1, y1, x2, y2)] in px -> lines of a YOLO label file."""
    out = []
    for c, x1, y1, x2, y2 in boxes:
        x1, x2 = np.clip(sorted((x1, x2)), 0, w)
        y1, y2 = np.clip(sorted((y1, y2)), 0, h)
        out.append(f"{c} {(x1 + x2) / 2 / w:.6f} {(y1 + y2) / 2 / h:.6f} {(x2 - x1) / w:.6f} {(y2 - y1) / h:.6f}")
    return out


class Labeler:
    def __init__(self, folder="dataset"):
        self.folder = folder
        for d in ("images", "labels"):
            os.makedirs(os.path.join(folder, d), exist_ok=True)
        self.count = [0] * len(CLASSES)
        self.empty = 0
        for f in os.listdir(os.path.join(folder, "labels")):
            with open(os.path.join(folder, "labels", f)) as fh:
                self.add_count([int(line.split()[0]) for line in fh if line.strip()])
        self.frozen, self.boxes, self.open_box, self.drag = None, [], None, None

    def add_count(self, classes):
        for c in classes:
            self.count[c] += 1
        self.empty += not classes

    def freeze(self, frame, suggested=()):
        self.frozen, self.boxes = frame.copy(), list(suggested)
        self.open_box = self.drag = None

    def mouse(self, event, x, y, *_):
        if self.frozen is None:
            return
        if event == cv2.EVENT_LBUTTONDOWN:
            self.drag, self.open_box = (x, y), None
        elif self.drag and event in (cv2.EVENT_MOUSEMOVE, cv2.EVENT_LBUTTONUP):
            self.open_box = (*self.drag, x, y)
            if event == cv2.EVENT_LBUTTONUP:
                self.drag = None
                if min(abs(self.open_box[0] - x), abs(self.open_box[1] - y)) < MIN_SIDE:
                    self.open_box = None

    def name(self, c):
        """1/2/3: name the box just drawn, else rename the last one."""
        if self.open_box:
            self.boxes.append((c, *self.open_box))
            self.open_box = None
        elif self.boxes:
            self.boxes[-1] = (c, *self.boxes[-1][1:])

    def undo(self):
        if self.open_box:
            self.open_box = None
        elif self.boxes:
            self.boxes.pop()

    def save(self):
        if self.open_box:          # drawn but not named yet
            return False
        h, w = self.frozen.shape[:2]
        name = time.strftime("%m%d_%H%M%S") + f"_{time.time_ns() // 1000000 % 1000:03d}"
        cv2.imwrite(os.path.join(self.folder, "images", name + ".jpg"), self.frozen)
        with open(os.path.join(self.folder, "labels", name + ".txt"), "w") as f:
            f.write("\n".join(to_yolo(self.boxes, w, h)))
        self.add_count([b[0] for b in self.boxes])
        self.frozen = None
        return True

    def draw(self, live):
        img = (live if self.frozen is None else self.frozen).copy()
        if self.frozen is None:
            text = "SPACE: chup   Q: thoat"
        else:
            for c, x1, y1, x2, y2 in self.boxes:
                cv2.rectangle(img, (int(x1), int(y1)), (int(x2), int(y2)), COLORS[c], 2)
                cv2.putText(img, SHOW[c], (int(x1), int(min(y1, y2)) - 5), 0, 0.6, COLORS[c], 2)
            if self.open_box:
                cv2.rectangle(img, self.open_box[:2], self.open_box[2:], (255, 255, 255), 1)
            text = ("Bam 1 chai  2 cam  3 bong" if self.open_box
                    else "Keo chuot khoanh vat  Z: xoa khung  ENTER: luu  ESC: bo anh")
        bar = np.zeros((56, img.shape[1], 3), np.uint8)
        cv2.putText(bar, text, (8, 22), 0, 0.55, (255, 255, 255), 1)
        cv2.putText(bar, "   ".join(f"{n}: {k}" for n, k in zip(SHOW, self.count)) + f"   khong co vat: {self.empty}",
                    (8, 46), 0, 0.55, (0, 255, 0), 1)
        return np.vstack([img, bar])


def main():
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import CompressedImage
    from ultralytics import YOLO

    model = YOLO("yolov8s.pt")
    rclpy.init()
    node = rclpy.create_node("label")
    last = {}
    node.create_subscription(CompressedImage, "/camera/image_raw/compressed",
                             lambda m: last.update(jpg=m.data), qos_profile_sensor_data)
    lab = Labeler()
    win = "Chup va khoanh vat"
    cv2.namedWindow(win)
    cv2.setMouseCallback(win, lab.mouse)
    print("Đợi ảnh từ camera (./scripts/camera.sh phải đang chạy)...", flush=True)
    live = None
    while True:
        rclpy.spin_once(node, timeout_sec=0.02)
        if "jpg" in last:
            frame = cv2.imdecode(np.frombuffer(last.pop("jpg"), np.uint8), cv2.IMREAD_COLOR)
            live = frame if frame is not None else live
        if live is None:
            continue
        cv2.imshow(win, lab.draw(live))
        key = cv2.waitKey(10) & 0xFF
        if lab.frozen is None:
            if key == ord(" "):
                r = model.predict(live, conf=0.25, verbose=False)[0]
                lab.freeze(live, [(CLASSES.index(r.names[int(c)]), *map(int, b)) for b, c in
                                  zip(r.boxes.xyxy.tolist(), r.boxes.cls.tolist()) if r.names[int(c)] in CLASSES])
            elif key == ord("q"):
                break
        elif key in (ord("1"), ord("2"), ord("3")):
            lab.name(key - ord("1"))
        elif key == ord("z"):
            lab.undo()
        elif key in (10, 13):
            lab.save()
        elif key == 27:
            lab.frozen = None
    cv2.destroyAllWindows()
    rclpy.shutdown()


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        pass
