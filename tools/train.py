"""Fine-tune YOLOv8s on dataset/ (made with tools/label.py), compare it with the stock model and the
one in use on pictures none of them should know, save the result as arm_objects.pt."""
import argparse
import os
import shutil

import cv2
import numpy as np

CLASSES = ["bottle", "orange", "sports ball"]
SHOW = ["chai", "cam", "bóng"]
ROUND = (1, 2)                     # orange and ball: the outline is the ellipse that fills the box
COCO = {39: 0, 49: 1, 32: 2}       # ids of the same objects in the everyday pictures of COCO
COCO_ZIP = "https://github.com/ultralytics/assets/releases/download/v0.0.0/coco128-seg.zip"


def split(kinds):
    """kinds: {picture: classes in it}. Of each kind every 5th block of consecutive pictures is for
    testing: neighbours (above all those of one video) look alike, so mixing them picture by picture
    would make the test too easy."""
    val = set()
    for kind in set(kinds.values()):
        names = sorted(n for n in kinds if kinds[n] == kind)
        block = max(1, min(5, len(names) // 10), len(names) // 25)
        val |= {n for i, n in enumerate(names) if i // block % 5 == 4}
    return sorted(set(kinds) - val), sorted(val)


def iou(a, b):
    w = min(a[2], b[2]) - max(a[0], b[0])
    h = min(a[3], b[3]) - max(a[1], b[1])
    if w <= 0 or h <= 0:
        return 0.0
    inter = w * h
    return inter / ((a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1]) - inter)


def match(truth, found):
    """truth, found: [(class name, box)]. -> (right name and place, wrong detections)."""
    left, ok = list(truth), 0
    for name, box in found:
        hit = next((t for t in left if t[0] == name and iou(t[1], box) >= 0.5), None)
        if hit:
            left.remove(hit)
            ok += 1
    return ok, len(found) - ok


def read_label(path, w, h):
    """YOLO label file -> [(class id, box x1 y1 x2 y2, outline Nx2 or None)] in px. A line holds
    either a box (centre, size) or an outline (from a video)."""
    out = []
    with open(path) as f:
        for line in f:
            v = [float(x) for x in line.split()]
            if len(v) == 5:
                x, y, bw, bh = v[1] * w, v[2] * h, v[3] * w, v[4] * h
                out.append((int(v[0]), (x - bw / 2, y - bh / 2, x + bw / 2, y + bh / 2), None))
            elif len(v) > 6:
                pts = np.array(v[1:]).reshape(-1, 2) * (w, h)
                out.append((int(v[0]), (*pts.min(0), *pts.max(0)), pts))
    return out


def outline(c, box, mask=None):
    """Outline (Nx2 px) of an object that was drawn as a box. Training turns the pictures: without
    an outline the box of a turned object comes out too big (a ball: 15 % on average at +-20 deg)."""
    x1, y1, x2, y2 = box
    if c in ROUND:
        t = np.linspace(0, 2 * np.pi, 32, endpoint=False)
        return np.stack([(x1 + x2) / 2 + (x2 - x1) / 2 * np.cos(t), (y1 + y2) / 2 + (y2 - y1) / 2 * np.sin(t)], 1)
    if mask is not None and len(mask) > 2 and iou((*mask.min(0), *mask.max(0)), box) > 0.8:
        return mask
    return np.array([(x1, y1), (x2, y1), (x2, y2), (x1, y2)], float)


def vary(img, rng):
    """The same picture as the robot may see it: blurred by motion, another light, more noise."""
    img = img.astype(np.float32)
    n = int(rng.integers(1, 18))
    if n > 2:
        t, c = rng.uniform(0, np.pi), (n - 1) / 2
        dx, dy = c * np.cos(t), c * np.sin(t)
        k = np.zeros((n, n), np.float32)
        cv2.line(k, (round(c - dx), round(c - dy)), (round(c + dx), round(c + dy)), 1.0)
        img = cv2.filter2D(img, -1, k / k.sum())
    img = img * rng.uniform(0.85, 1.15, 3).astype(np.float32)
    img = 255 * (img.clip(0, 255) / 255) ** rng.uniform(0.6, 1.7)
    img = img + rng.normal(0, rng.uniform(0, 8), img.shape)
    return img.clip(0, 255).astype(np.uint8)


def write(folder, name, img, objects):
    """objects: [(class id, outline)]"""
    h, w = img.shape[:2]
    cv2.imwrite(os.path.join(folder, "images", name + ".jpg"), img)
    with open(os.path.join(folder, "labels", name + ".txt"), "w") as f:
        f.write("\n".join(" ".join([str(c)] + [f"{v:.5f}" for v in (np.asarray(p) / (w, h)).clip(0, 1).ravel()])
                          for c, p in objects))
    return os.path.join(folder, "images", name + ".jpg")


def prepare(root, train, val, sam, seed=0):
    """Pictures and outlines for the training in dataset/work -> lists of picture files."""
    work, rng = os.path.join(root, "work"), np.random.default_rng(seed)
    shutil.rmtree(work, ignore_errors=True)
    for d in ("images", "labels"):
        os.makedirs(os.path.join(work, d))
    files = {"train": [], "val": []}
    for part, names in (("train", train), ("val", val)):
        for n in names:
            img = cv2.imread(os.path.join(root, "images", n))
            if img is None:
                continue
            h, w = img.shape[:2]
            objects = read_label(os.path.join(root, "labels", n[:-4] + ".txt"), w, h)
            ask = [box for c, box, mask in objects if mask is None and c not in ROUND]
            masks = iter(sam(img, ask) if ask else [])
            objects = [(c, mask if mask is not None else outline(c, box, None if c in ROUND else next(masks)))
                       for c, box, mask in objects]
            files[part].append(write(work, n[:-4], img, objects))
            if part == "train":
                files[part].append(write(work, n[:-4] + "_v", vary(img, rng), objects))
    return files


def everyday(root):
    """128 everyday pictures of COCO: so the model does not forget what is NOT one of our objects."""
    import urllib.request
    import zipfile
    folder, out = os.path.join(root, "coco128-seg"), []
    try:
        if not os.path.isdir(folder):
            path, _ = urllib.request.urlretrieve(COCO_ZIP)
            with zipfile.ZipFile(path) as z:
                z.extractall(root)
            os.remove(path)
    except OSError as exc:
        print(f"Không tải được ảnh COCO, train không có chúng ({exc})")
        return out
    pictures = os.path.join(folder, "images", "train2017")
    for n in sorted(os.listdir(pictures)):
        img = cv2.imread(os.path.join(pictures, n))
        label = os.path.join(folder, "labels", "train2017", n[:-4] + ".txt")
        objects = read_label(label, img.shape[1], img.shape[0]) if os.path.exists(label) else []
        out.append(write(os.path.join(root, "work"), "coco_" + n[:-4], img,
                         [(COCO[c], mask) for c, _, mask in objects if c in COCO]))
    return out


def score(model, images, conf=0.3):
    """-> per class [objects in the pictures, found], number of wrong detections"""
    count, wrong = np.zeros((len(CLASSES), 2), int), 0
    for im in images:
        r = model.predict(im, conf=conf, verbose=False)[0]
        label = im.replace("/images/", "/labels/").replace(".jpg", ".txt")
        truth = [(CLASSES[c], box) for c, box, _ in read_label(label, r.orig_shape[1], r.orig_shape[0])]
        found = [(r.names[int(c)], b) for b, c in zip(r.boxes.xyxy.tolist(), r.boxes.cls.tolist())
                 if r.names[int(c)] in CLASSES]
        for k, name in enumerate(CLASSES):
            t = [x for x in truth if x[0] == name]
            ok, bad = match(t, [x for x in found if x[0] == name])
            count[k] += (len(t), ok)
            wrong += bad
    return count, wrong


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--epochs", type=int, default=40)
    ap.add_argument("--batch", type=int, default=8)
    ap.add_argument("--imgsz", type=int, default=640)
    ap.add_argument("--data", default="dataset")
    ap.add_argument("--model", default="yolov8s.pt")
    ap.add_argument("--out", default="arm_objects.pt")
    a = ap.parse_args()
    root = os.path.abspath(a.data)
    folder = os.path.join(root, "images")
    names = [f for f in os.listdir(folder) if f.endswith(".jpg")] if os.path.isdir(folder) else []
    names = [n for n in names if os.path.exists(os.path.join(root, "labels", n[:-4] + ".txt"))]
    if len(names) < 50:
        raise SystemExit(f"!! Mới có {len(names)} ảnh đã khoanh, cần ít nhất 50 (nên khoảng 300). Chạy ./scripts/label.sh, phím v")
    from ultralytics import SAM, YOLO

    outliner = SAM("mobile_sam.pt")    # outlines of the bottles that were drawn as a box

    def sam(img, boxes):
        r = outliner.predict(img, bboxes=[list(b) for b in boxes], verbose=False)[0]
        masks = [] if r.masks is None else r.masks.xy
        return masks if len(masks) == len(boxes) else [None] * len(boxes)

    train, val = split({n: frozenset(c for c, _, _ in read_label(os.path.join(root, "labels", n[:-4] + ".txt"), 1, 1))
                        for n in names})
    print(f"{len(train)} ảnh để học, {len(val)} ảnh để kiểm tra. Đang chuẩn bị ảnh...", flush=True)
    files = prepare(root, train, val, sam)
    files["train"] += everyday(root)
    for part, paths in files.items():
        with open(os.path.join(root, part + ".txt"), "w") as f:
            f.write("\n".join(paths))
    with open(os.path.join(root, "data.yaml"), "w") as f:
        f.write(f"path: {root}\ntrain: train.txt\nval: val.txt\nnames: {CLASSES}\n")

    model = YOLO(a.model)
    # Seen from above an object can lie in any direction; copy_paste puts objects on other backgrounds.
    # No early stop: YOLO's own score (exact boxes) is best right at the start, when the model has
    # hardly learned our objects yet. For the same reason best.pt is only one of two candidates below.
    model.train(data=os.path.join(root, "data.yaml"), epochs=a.epochs, imgsz=a.imgsz, batch=a.batch, patience=0,
                workers=2, degrees=180, flipud=0.5, copy_paste=0.5, copy_paste_mode="mixup",
                project=os.path.abspath("runs"), name="arm")
    result = {}
    for label, m in ((f"{a.model[:-3]} gốc", a.model), ("model đang dùng", a.out),
                     ("model mới", str(model.trainer.best)), ("model mới", str(model.trainer.last))):
        if os.path.exists(m):
            count, wrong = score(YOLO(m), files["val"])
            points = count[:, 1].sum() - wrong
            if label not in result or points >= result[label][0]:
                result[label] = (points, count, wrong, m)
    print(f"\n{'Nhận đúng / có trong ảnh':<26}" + "".join(f"{n:>10}" for n in SHOW) + f"{'nhận sai':>12}")
    for label, (_, count, wrong, _) in result.items():
        print(f"{label:<26}" + "".join(f"{f'{ok}/{n}':>10}" for n, ok in count) + f"{wrong:>12}")
    points, count, _, best = result["model mới"]
    weak = [f"{SHOW[k]} ({ok}/{n})" for k, (n, ok) in enumerate(count) if ok < 0.9 * n or n < 10]
    if weak:
        print(f"Còn yếu hoặc còn ít ảnh: {', '.join(weak)}. Quay thêm video của vật đó (./scripts/label.sh, phím v).")
    if points < max(r[0] for r in result.values()):
        print(f"\n!! Model mới kém hơn nên KHÔNG dùng, giữ model cũ. File: {best}")
        return
    name = a.out[:-3]
    if os.path.exists(a.out):
        shutil.copy(a.out, name + "_old.pt")
    shutil.copy(best, a.out)
    shutil.rmtree(name + "_openvino_model", ignore_errors=True)   # made from an older model
    print(f"\nĐã lưu {a.out}, start.sh sẽ tự dùng. Biểu đồ: {os.path.dirname(os.path.dirname(best))}")


if __name__ == "__main__":
    main()
