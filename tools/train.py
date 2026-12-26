"""Fine-tune YOLOv8s on dataset/ (made with tools/label.py), compare it with the stock model on
pictures neither was trained on, save the result as arm_objects.pt."""
import argparse
import os
import shutil

CLASSES = ["bottle", "orange", "sports ball"]


def split(names, block=5):
    """Every 5th block of consecutive pictures is for testing: neighbours look alike, so mixing
    them picture by picture would make the test too easy."""
    names = sorted(names)
    val = [n for i, n in enumerate(names) if i // block % 5 == 4]
    return [n for n in names if n not in set(val)], val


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


def read_truth(path, w, h):
    out = []
    with open(path) as f:
        for line in f:
            if line.strip():
                c, x, y, bw, bh = (float(v) for v in line.split())
                out.append((CLASSES[int(c)], ((x - bw / 2) * w, (y - bh / 2) * h, (x + bw / 2) * w, (y + bh / 2) * h)))
    return out


def score(model, images, conf=0.3):
    total = ok = wrong = 0
    for im in images:
        r = model.predict(im, conf=conf, verbose=False)[0]
        truth = read_truth(im.replace("/images/", "/labels/").replace(".jpg", ".txt"), r.orig_shape[1], r.orig_shape[0])
        found = [(r.names[int(c)], b) for b, c in zip(r.boxes.xyxy.tolist(), r.boxes.cls.tolist())
                 if r.names[int(c)] in CLASSES]
        a, b = match(truth, found)
        total, ok, wrong = total + len(truth), ok + a, wrong + b
    return total, ok, wrong


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--epochs", type=int, default=60)
    ap.add_argument("--batch", type=int, default=8)
    ap.add_argument("--imgsz", type=int, default=640)
    ap.add_argument("--data", default="dataset")
    a = ap.parse_args()
    root = os.path.abspath(a.data)
    folder = os.path.join(root, "images")
    names = [f for f in os.listdir(folder) if f.endswith(".jpg")] if os.path.isdir(folder) else []
    if len(names) < 50:
        raise SystemExit(f"!! Mới có {len(names)} ảnh, cần ít nhất 50 (nên khoảng 300). Chạy ./scripts/label.sh")
    from ultralytics import YOLO

    train, val = split(names)
    for part, files in (("train", train), ("val", val)):
        with open(os.path.join(root, part + ".txt"), "w") as f:
            f.write("\n".join(os.path.join(folder, n) for n in files))
    with open(os.path.join(root, "data.yaml"), "w") as f:
        f.write(f"path: {root}\ntrain: train.txt\nval: val.txt\nnames: {CLASSES}\n")
    print(f"{len(train)} ảnh để học, {len(val)} ảnh để kiểm tra", flush=True)

    model = YOLO("yolov8s.pt")
    model.train(data=os.path.join(root, "data.yaml"), epochs=a.epochs, imgsz=a.imgsz, batch=a.batch, patience=15,
                workers=2, degrees=20, project=os.path.abspath("runs"), name="arm")
    best = str(model.trainer.best)
    images, points = [os.path.join(folder, n) for n in val], []
    print(f"\n{'Trên ảnh kiểm tra':<22}{'nhận đúng':>14}{'nhận sai':>12}")
    for label, m in (("YOLOv8s gốc", "yolov8s.pt"), ("model mới", best)):
        total, ok, wrong = score(YOLO(m), images)
        points.append(ok - wrong)
        print(f"{label:<22}{f'{ok}/{total}':>14}{wrong:>12}")
    if points[1] < points[0]:
        print(f"\n!! Model mới kém hơn model gốc nên KHÔNG dùng. Chụp thêm ảnh rồi train lại. File: {best}")
        return
    shutil.copy(best, "arm_objects.pt")
    shutil.rmtree("arm_objects_openvino_model", ignore_errors=True)   # made from an older model
    print(f"\nĐã lưu arm_objects.pt, start.sh sẽ tự dùng. Biểu đồ: {os.path.dirname(os.path.dirname(best))}")


if __name__ == "__main__":
    main()
