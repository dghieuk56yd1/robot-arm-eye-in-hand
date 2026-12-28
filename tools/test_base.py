#!/usr/bin/env python3
"""How fast does the base really turn? A servo does not tell, but the camera on the wrist sees when the picture stops
moving. Turns the base alone, then while other servos run, too, and writes what it reached into ibvs.yaml: start.sh
never asks for more, or the arm swings to and fro after its own movement. No ROS, no YOLO.

  ./scripts/test_base.sh        (close start.sh first)
"""
import re
import sys
import threading
import time
from pathlib import Path

import cv2
import numpy as np

from arm_cli import Arm
from test_servo import Test

SETTINGS = Path(__file__).resolve().parent.parent / "ros2_ws/src/arm_ibvs/config/ibvs.yaml"
ESP32 = (45, 90)                       # deg/s and deg/s^2: the ESP32 lets the base go no faster (main.cpp)
POSE = [0.0, 0.0, 79.0, 0.0, 83.0]     # deg, about the search pose: the camera looks at the table, finger tips 14 cm up
WAYS = (10, 25, 50, 50, 25, 10)        # deg, there and back
SHARE = 0.2                            # below this part of its top speed the base counts as standing
SHAKE = [0.0, 4.0, 4.0, 0.0, 6.0]      # deg: so far the other joints go to and fro to load the supply,
LOAD_S = 1.0                           # s, while the base starts its longest way
GOOD = 0.8                             # of what the ESP32 allows


def sideways(before, now) -> float:
    """px the picture has moved to the side, nan if there is nothing in it to hold on to"""
    dots = cv2.goodFeaturesToTrack(before[:190], 150, 0.02, 6)       # not the lower part: the gripper never moves in it
    if dots is None:
        return np.nan
    after, ok, _ = cv2.calcOpticalFlowPyrLK(before, now, dots, None, winSize=(21, 21), maxLevel=4,
                                            minEigThreshold=0.002)       # real edges only: noise seems to stand still
    way = (after - dots)[ok.ravel() == 1, 0, 0]
    return float(np.median(way)) if len(way) >= 6 else np.nan


class Eye:
    """The camera, and how fast its picture moves sideways."""

    def __init__(self, device):
        self.camera = cv2.VideoCapture(device, cv2.CAP_V4L2)
        for what, value in ((cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG")), (cv2.CAP_PROP_FRAME_WIDTH, 640),
                            (cv2.CAP_PROP_FRAME_HEIGHT, 480), (cv2.CAP_PROP_FPS, 30)):
            self.camera.set(what, value)
        self.speeds = []               # (time, px/s)
        self.on = True
        self.thread = threading.Thread(target=self.watch, daemon=True)
        self.thread.start()

    def close(self):
        self.on = False
        self.thread.join(2.0)

    def watch(self):
        last = None
        while self.on:
            ok, picture = self.camera.read()
            now = time.time()
            if not ok:
                time.sleep(0.1)
                continue
            grey = cv2.resize(cv2.cvtColor(picture, cv2.COLOR_BGR2GRAY), (320, 240))
            if last:
                self.speeds.append((now, sideways(last[1], grey) / max(now - last[0], 0.01)))
            last = now, grey

    def since(self, start):
        """Times and speeds since `start`; one wrong picture in between does not count"""
        t, v = np.array([x for x in self.speeds if x[0] > start and x[1] == x[1]] or [(start, 0.0)]).T
        v = np.pad(v, 1, mode="edge")
        return t, np.abs(np.median([v[:-2], v[1:-1], v[2:]], axis=0))


def turn(test, eye, angle, load=False):
    """Turn the base to `angle` as fast as it can. -> s it was moving, s from the command until it stood;
    None if the camera could not tell"""
    start = time.time()
    test.arm.q[0] = angle
    while time.time() - start < 12.0:
        now = time.time() - start
        side = 0 if not load or now > LOAD_S else 1 if int(now / 0.25) % 2 else -1
        test.arm.q[1:5] = [p + side * s for p, s in zip(POSE[1:], SHAKE[1:])]
        test.wait(0.05)
        t, v = eye.since(start)
        if len(t) < 10 or v.max() < 20.0 or t[-1] < time.time() - 0.3:
            continue
        moving = t[v > SHARE * np.percentile(v[v > 0.3 * v.max()], 80)]
        if t[-1] - moving[-1] > 0.8 and moving[-1] - moving[0] > 0.2:
            return moving[-1] - moving[0] + 0.03, moving[-1] - start
    return None


def duration(way, speed, accel):
    """s a base with this top speed and acceleration needs for `way` deg, without the slow start and end (see SHARE)"""
    top = np.minimum(speed, np.sqrt(way * accel))
    return way / top + (1 - 2 * SHARE) * top / accel


def fit(ways, times):
    """-> deg/s, deg/s^2 that explain the times best"""
    speed, accel = np.meshgrid(np.arange(5.0, 61.0), np.arange(10.0, 151.0, 2.0))
    error = sum((duration(w, speed, accel) - t) ** 2 for w, t in zip(ways, times))
    best = np.unravel_index(np.argmin(error), error.shape)
    return min(float(speed[best]), ESP32[0]), min(float(accel[best]), ESP32[1])


def measure(test, eye):
    """-> (deg/s, deg/s^2) of the base alone, deg/s while other servos run, too; None if the camera could not tell"""
    ways, times, late = [], [], {False: [], True: []}
    for way, load in [(w, False) for w in WAYS] + [(WAYS[2], True)] * 2:
        test.go(0, -way / 2, 10)       # to where these turns begin
        test.wait(1.0)
        for angle in (way / 2, -way / 2):
            found = turn(test, eye, angle, load)
            print(f"      quay {way} độ{', các servo khác cùng chạy' if load else ''}: "
                  + (f"{found[1]:.1f} giây" if found else "không đo được"))
            if found and not load:
                ways.append(way)
                times.append(found[0])
            if found and way == WAYS[2]:
                late[load].append(found[1])
        if not times:
            return None                # an empty table: do not go on for minutes
    if len(set(ways)) < len(set(WAYS)) or not all(late.values()):
        return None
    alone = fit(ways, times)
    return alone, alone[0] * float(np.clip(1 - (np.median(late[True]) - np.median(late[False])) / LOAD_S, 0.2, 1.0))


def verdict(alone, loaded):
    """deg/s of the base alone and while other servos run, too. -> lines to print"""
    if loaded < 0.75 * alone:
        return ["SỤT ÁP: các servo khác cùng chạy thì đế chậm hẳn, tức là nguồn 5 V hoặc dây nguồn yếu.",
                "Chạy ./scripts/test_power.sh để đo, thêm dây to 1-1.5 mm2 cho cả V và G, nguồn cần từ 10 A."]
    if alone >= GOOD * ESP32[0]:
        return ["Đế khỏe, quay đủ nhanh cả khi các servo khác cùng chạy."]
    return ["ĐẾ YẾU ngay cả khi quay một mình. Làm lần lượt, mỗi bước xong chạy lại bài này:",
            "Bước 1: tắt nguồn 5 V, xoay đế bằng tay: nặng hoặc kẹt thì nới ốc đế, gỡ dây bị vướng, siết vít giữa horn.",
            "Bước 2: ./scripts/test_power.sh, đo V-G lúc đế đang quay, phải từ 4.8 V trở lên.",
            "Bước 3: cả hai đều tốt thì thay servo đế."]


def save(speed, accel):
    """The base is the first number of servo_speed and servo_accel in ibvs.yaml"""
    text = SETTINGS.read_text()
    for name, value in (("servo_speed", speed), ("servo_accel", accel)):
        text, n = re.subn(rf"(?m)^(\s*{name}: \[)[\d.]+", rf"\g<1>{value:.1f}", text)
        if n != 1:
            raise SystemExit(f"!! Không tìm thấy dòng {name} trong {SETTINGS}")
    SETTINGS.write_text(text)


def main(arm, eye):
    arm.ask_version()                  # waits until the first state has arrived
    if arm.state is None:
        raise SystemExit("!! ESP32 không trả lời: cắm lại cáp USB rồi chạy lại.")
    if not eye.speeds:
        raise SystemExit("!! Không có hình từ camera: tắt start.sh, cắm lại camera rồi chạy lại.")
    print("""
=== Đo đế quay thật nhanh bao nhiêu, khoảng 2 phút ===
Đặt vài vật nhỏ nhiều màu, cao dưới 8 cm, lên bàn trước mặt robot cho camera có cái để nhìn, rồi đừng chạm vào.
Đỡ tay lúc bắt đầu. Có gì bất thường thì tắt nguồn 5 V. Ctrl+C: dừng.""")
    input("Bấm Enter để bắt đầu: ")
    arm.q = list(arm.state)
    test = Test.__new__(Test)          # only its movements
    test.arm, test.keys = arm, []
    for i in (1, 2, 4, 3):             # upright first, then down to look at the table
        test.go(i, 0.0, 25)
    test.go(0, 0.0, 10)
    test.go_all(POSE, 25)
    found = measure(test, eye)
    test.go(0, 0.0, 10)
    test.go_all([0.0] * 5, 25)
    print("\n=== KẾT QUẢ, chụp màn hình từ đây ===")
    if not found:
        raise SystemExit("Không đo được: camera thấy quá ít chi tiết. Thêm đèn, đặt thêm vài vật lên bàn rồi chạy lại.")
    (speed, accel), loaded = found
    print(f"Đế quay một mình: {speed:.0f} độ/giây, tăng tốc {accel:.0f} độ/giây² (ESP32 cho phép {ESP32[0]} và {ESP32[1]})")
    print(f"Các servo khác cùng chạy: {loaded:.0f} độ/giây")
    print("KẾT LUẬN")
    for line in verdict(speed, loaded):
        print("- " + line)
    accel *= loaded / speed
    save(loaded, accel)
    print(f"Đã ghi {loaded:.0f} và {accel:.0f} vào ibvs.yaml, start.sh dùng luôn.")
    print("Tay đang đứng thẳng: đỡ tay trước khi tắt nguồn 5 V.")


if __name__ == "__main__":
    camera = Eye(sys.argv[2])
    try:
        main(Arm(sys.argv[1]), camera)
    except (KeyboardInterrupt, EOFError):
        print("\nĐã dừng. Tay giữ nguyên tư thế: đỡ tay trước khi tắt nguồn 5 V.")
    finally:
        camera.close()
