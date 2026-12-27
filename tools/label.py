"""Take training pictures with the wrist camera and draw the boxes in the same window.

V records a video while you move the object: draw the box on its first picture only, SAM 2 follows
the object through the rest, then click the pictures it got wrong.
SPACE takes one picture (YOLO suggests boxes), drag with the mouse to draw one, 1/2/3 names it.
Saves dataset/images/*.jpg and dataset/labels/*.txt (YOLO format; boxes, or outlines from a video).
"""
import os
import tempfile
import time

import cv2
import numpy as np

# same names as the stock model, so either model works with the rest of the robot
CLASSES = ["bottle", "orange", "sports ball"]
SHOW = ["chai", "cam", "bong"]
COLORS = [(0, 200, 255), (0, 128, 255), (255, 160, 0)]
MIN_SIDE = 8
SAM = "sam2.1_t.pt"  # follows an object through a video
CLIP_FPS = 10        # pictures per second kept of a video
CLIP_MAX = 90        # s
CLIP_EVERY = 4       # every 4th of them becomes a training picture (neighbours look alike)
PAGE = (4, 3)        # pictures per page of the check (columns, rows)


def to_yolo(boxes, w, h):
    """[(class, x1, y1, x2, y2)] in px -> lines of a YOLO label file."""
    out = []
    for c, x1, y1, x2, y2 in boxes:
        x1, x2 = np.clip(sorted((x1, x2)), 0, w)
        y1, y2 = np.clip(sorted((y1, y2)), 0, h)
        out.append(f"{c} {(x1 + x2) / 2 / w:.6f} {(y1 + y2) / 2 / h:.6f} {(x2 - x1) / w:.6f} {(y2 - y1) / h:.6f}")
    return out


def outline(mask):
    """Outline (Nx2 px) of an object mask: the main part and other big ones (a finger can cut the
    object in two), without the specks SAM leaves elsewhere. None if there is nothing."""
    parts, _ = cv2.findContours(mask.astype(np.uint8), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    area = [cv2.contourArea(p) for p in parts]
    if not parts or max(area) < MIN_SIDE ** 2 / 2:
        return None
    return cv2.convexHull(np.vstack([p for p, a in zip(parts, area) if a > 0.2 * max(area)]))[:, 0]


def follow(jpgs, boxes, progress=lambda k: None, model=SAM, size=512):
    """Follow the objects in `boxes` [(class, x1, y1, x2, y2)] of the first picture through a video.
    -> for each picture [outline of each object, None where it is not seen]"""
    from ultralytics.models.sam import SAM2VideoPredictor
    decode = lambda j: cv2.imdecode(np.frombuffer(j, np.uint8), cv2.IMREAD_COLOR)  # noqa: E731
    h, w = decode(jpgs[0]).shape[:2]
    found = []
    with tempfile.TemporaryDirectory() as d:
        path = os.path.join(d, "clip.avi")
        video = cv2.VideoWriter(path, cv2.VideoWriter_fourcc(*"MJPG"), CLIP_FPS, (w, h))
        for j in jpgs:
            video.write(decode(j))
        video.release()
        sam = SAM2VideoPredictor(overrides=dict(model=model, imgsz=size, conf=0.25, task="segment",
                                                mode="predict", save=False, verbose=False))
        for r in sam(source=path, bboxes=[list(b[1:]) for b in boxes], stream=True):
            row = [None] * len(boxes)
            if r.masks is not None:
                for mask, k in zip(r.masks.data.cpu().numpy(), r.boxes.cls.int().tolist()):
                    row[k] = outline(mask)
            found.append(row)
            progress(len(found))
    return found


def pick(found, every=CLIP_EVERY, reach=5):
    """Numbers of the pictures worth saving: every object seen, none that suddenly changed its size
    (SAM took in a finger or lost half of the object), and something moved since the last one."""
    box = np.array([[(*o.min(0), *o.max(0)) if o is not None else [np.nan] * 4 for o in row] for row in found], float)
    area = (box[..., 2] - box[..., 0]) * (box[..., 3] - box[..., 1])
    out, last = [], None
    for k in range(len(found)):
        if (last is not None and k - last < every) or np.isnan(area[k]).any():
            continue
        usual = np.nanmedian(area[max(0, k - reach):k + reach + 1], axis=0)
        if ((area[k] > 1.6 * usual) | (area[k] < usual / 1.6)).any():
            continue
        if last is not None and np.abs(box[k] - box[last]).max() < 5:
            continue
        out.append(k)
        last = k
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

    def freeze(self, frame):
        self.frozen, self.boxes = frame.copy(), []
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

    def save_clip(self, jpgs, rows):
        """rows: {number of the picture: [(class, outline)]}, in the order of the video"""
        start = time.strftime("%m%d_%H%M%S")
        for k, objects in rows.items():
            name = f"{start}_v{k:04d}"
            with open(os.path.join(self.folder, "images", name + ".jpg"), "wb") as f:
                f.write(jpgs[k])
            h, w = self.frozen.shape[:2]
            with open(os.path.join(self.folder, "labels", name + ".txt"), "w") as f:
                f.write("\n".join(f"{c} " + " ".join(f"{v:.5f}" for v in (o / (w, h)).clip(0, 1).ravel())
                                  for c, o in objects))
            self.add_count([c for c, _ in objects])
        self.frozen = None

    def draw(self, live, seconds=None):
        img = (live if self.frozen is None else self.frozen).copy()
        if seconds is not None:
            cv2.circle(img, (24, 24), 10, (0, 0, 255), -1)
            text = f"DANG QUAY {seconds:.0f} s.  V: dung quay"
        elif self.frozen is None:
            text = "V: quay video   SPACE: chup 1 anh   Q: thoat"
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


class Check:
    """Pages of pictures from a video: a click drops a wrong one (another click takes it back)."""

    def __init__(self, jpgs, rows):
        self.jpgs, self.rows, self.keys = jpgs, rows, list(rows)
        self.page, self.wrong = 0, set()
        self.pages = max(1, -(-len(self.keys) // (PAGE[0] * PAGE[1])))

    def mouse(self, event, x, y, *_):
        if event == cv2.EVENT_LBUTTONDOWN and x < 320 * PAGE[0] and y < 240 * PAGE[1]:
            n = self.page * PAGE[0] * PAGE[1] + y // 240 * PAGE[0] + x // 320
            if n < len(self.keys):
                self.wrong ^= {self.keys[n]}

    def draw(self):
        img = np.zeros((240 * PAGE[1] + 34, 320 * PAGE[0], 3), np.uint8)
        first = self.page * PAGE[0] * PAGE[1]
        for i, k in enumerate(self.keys[first:first + PAGE[0] * PAGE[1]]):
            pic = cv2.imdecode(np.frombuffer(self.jpgs[k], np.uint8), cv2.IMREAD_COLOR)
            for c, o in self.rows[k]:
                x1, y1, x2, y2 = (*o.min(0).astype(int), *o.max(0).astype(int))
                cv2.rectangle(pic, (x1, y1), (x2, y2), COLORS[c], 3)
                cv2.putText(pic, SHOW[c], (x1, y1 - 6), 0, 0.9, COLORS[c], 2)
            pic = cv2.resize(pic, (320, 240))
            if k in self.wrong:
                pic //= 3
                cv2.line(pic, (0, 0), (320, 240), (0, 0, 255), 4)
                cv2.line(pic, (320, 0), (0, 240), (0, 0, 255), 4)
            y, x = i // PAGE[0] * 240, i % PAGE[0] * 320
            img[y:y + 240, x:x + 320] = pic
            cv2.rectangle(img, (x, y), (x + 319, y + 239), (90, 90, 90), 1)
        cv2.putText(img, f"Trang {self.page + 1}/{self.pages}.  Bam chuot vao anh khoanh SAI de bo.  "
                    "ENTER: trang sau / luu   ESC: bo ca video", (8, 240 * PAGE[1] + 23), 0, 0.6, (255, 255, 255), 1)
        return img


def finish_clip(win, lab, jpgs):
    """The first picture of the video is labelled: do the rest, let the user check, save."""
    boxes = lab.boxes
    if not boxes:                      # nothing of ours in this video: one picture per second
        lab.save_clip(jpgs, {k: [] for k in range(0, len(jpgs), CLIP_FPS)})
        return

    def progress(k):
        img = lab.draw(None)
        cv2.rectangle(img, (0, 0), (int(img.shape[1] * k / len(jpgs)), 14), (0, 255, 0), -1)
        cv2.putText(img, f"May dang khoanh {k}/{len(jpgs)}...", (8, 40), 0, 0.7, (0, 255, 0), 2)
        cv2.imshow(win, img)
        cv2.waitKey(1)

    progress(0)
    found = follow(jpgs, boxes, progress)
    rows = {k: [(b[0], o) for b, o in zip(boxes, found[k])] for k in pick(found)}
    check = Check(jpgs, rows)
    cv2.setMouseCallback(win, check.mouse)
    while rows:
        cv2.imshow(win, check.draw())
        key = cv2.waitKey(30) & 0xFF
        if key in (10, 13):
            check.page += 1
            if check.page == check.pages:
                break
        elif key == 27:
            rows = {}
    cv2.setMouseCallback(win, lab.mouse)
    lab.save_clip(jpgs, {k: v for k, v in rows.items() if k not in check.wrong})
    print(f"Video {len(jpgs) / CLIP_FPS:.0f} giây: lưu {len(set(rows) - check.wrong)} ảnh", flush=True)


def main():
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import CompressedImage
    from ultralytics import YOLO
    from ultralytics.utils.downloads import attempt_download_asset

    model = YOLO("yolov8s.pt")
    attempt_download_asset(SAM)        # 75 MB, once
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
    live, clip, started = None, [], None      # clip: JPEGs of the video being recorded / labelled
    suggest = lambda: [(CLASSES.index(r.names[int(c)]), *map(int, b))  # noqa: E731
                       for r in model.predict(lab.frozen, conf=0.25, verbose=False)
                       for b, c in zip(r.boxes.xyxy.tolist(), r.boxes.cls.tolist()) if r.names[int(c)] in CLASSES]
    while True:
        rclpy.spin_once(node, timeout_sec=0.02)
        if "jpg" in last:
            jpg = bytes(last.pop("jpg"))
            frame = cv2.imdecode(np.frombuffer(jpg, np.uint8), cv2.IMREAD_COLOR)
            live = frame if frame is not None else live
            if frame is not None and started and time.time() - started > len(clip) / CLIP_FPS:
                clip.append(jpg)
        if live is None:
            continue
        cv2.imshow(win, lab.draw(live, time.time() - started if started else None))
        key = cv2.waitKey(10) & 0xFF
        if started:
            if key == ord("v") or time.time() - started > CLIP_MAX:
                started = None
                if clip:
                    lab.freeze(cv2.imdecode(np.frombuffer(clip[0], np.uint8), cv2.IMREAD_COLOR))
                    lab.boxes = suggest()
        elif lab.frozen is None:
            if key == ord("v"):
                clip, started = [], time.time()
            elif key == ord(" "):
                clip = []
                lab.freeze(live)
                lab.boxes = suggest()
            elif key == ord("q"):
                break
        elif key in (ord("1"), ord("2"), ord("3")):
            lab.name(key - ord("1"))
        elif key == ord("z"):
            lab.undo()
        elif key in (10, 13):
            if clip and not lab.open_box:
                finish_clip(win, lab, clip)
            else:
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
