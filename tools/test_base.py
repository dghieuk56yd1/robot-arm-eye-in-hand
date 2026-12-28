#!/usr/bin/env python3
"""How does the base really turn? A servo does not tell, but the picture of the camera on the wrist moves with it.
Turns the base alone, then while other servos run, too, compares it with what the ESP32 told the servo, and writes the
speed it reached into ibvs.yaml: start.sh never asks for more, or the arm swings to and fro after its own movement.
No ROS, no YOLO.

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
from test_servo import FIRMWARE, Test

REPO = Path(__file__).resolve().parent.parent
SETTINGS = REPO / "ros2_ws/src/arm_ibvs/config/ibvs.yaml"
LOG = REPO / "logs/test_base.csv"      # every turn: what the ESP32 told the servo, and what the picture did
ESP32 = (45, 90)                       # deg/s and deg/s^2: the ESP32 lets the base go no faster (main.cpp)
POSE = [0.0, 0.0, 79.0, 0.0, 83.0]     # deg, about the search pose: the camera looks at the table, finger tips 14 cm up
WAYS = (10, 25, 50, 50, 25, 10)        # deg, there and back
SHARE = 0.2                            # below this part of its top speed the base counts as standing
SHAKE = [0.0, 3.0, 3.0, 0.0, 3.0]      # deg: so far the other joints go to and fro to load the supply, about as
LOAD_S = 1.0                           # hard as start.sh moves them, for 1 s while the base starts its longest way
GOOD = 0.8                             # of what the ESP32 allows
LEAST = (16, 25)                       # deg/s and deg/s^2: never write less into ibvs.yaml (LEAST in ibvs_node.py). With
                                       # a number far too low the arm loses the object after every turn of the base
CREEP, STUCK = 4.0, 3.0                # deg/s of the slow turns; deg of friction or play from which it disturbs
STEP, CLOCK = 0.02, np.arange(0.0, 6.0, 0.02)      # s, the times at which the turns are compared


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
        return t, np.median([v[:-2], v[1:-1], v[2:]], axis=0)


def turn(test, eye, angle, load=False):
    """Turn the base to `angle` as fast as it can. -> s from the command until it stood, deg the ESP32 had told the
    servo and px the picture had moved at every moment of CLOCK; None if the camera could not tell"""
    start, told = time.time(), []
    test.arm.q[0] = angle
    while time.time() - start < 12.0:
        now = time.time() - start
        side = np.sin(2 * np.pi * now / LOAD_S) if load and now < LOAD_S else 0.0
        test.arm.q[1:5] = [p + side * s for p, s in zip(POSE[1:], SHAKE[1:])]
        test.wait(0.05, told)
        t, v = eye.since(start)
        fast = np.abs(v)
        if len(t) < 10 or fast.max() < 20.0 or t[-1] < time.time() - 0.3:
            continue
        moving = t[fast > SHARE * np.percentile(fast[fast > 0.3 * fast.max()], 80)]
        if t[-1] - moving[-1] > 0.8 and moving[-1] - moving[0] > 0.2:
            v[t > moving[-1] + 0.3] = 0.0                        # it stands: what is left are errors of the picture
            moved = np.interp(CLOCK, t - start, np.cumsum(v * np.diff(t, prepend=start)))
            t, law = np.array(told).T
            return moving[-1] - start, np.abs(np.interp(CLOCK, t - start, law) - law[0]), np.abs(moved)
    return None


def fit(turns):
    """Which base would have moved like that? -> its deg/s and deg/s^2, how well that explains the pictures (deg),
    and px the picture moves per deg"""
    speed, accel, late = [x.ravel() for x in np.meshgrid(
        np.arange(8.0, 60.0), np.array([8, 11, 15, 20, 25, 30, 35, 40, 50, 60, 75, 90, 120.0]), np.arange(0.05, 0.7, 0.05))]
    both = own = seen = 0.0
    for _, told, moved in turns:
        at = v = np.zeros(len(speed))
        for k, t in enumerate(CLOCK):
            ahead = np.interp(t - late, CLOCK, told) - at
            want = np.sign(ahead) * np.minimum(np.sqrt(2 * accel * np.abs(ahead)), speed)
            v = v + np.clip(want - v, -accel * STEP, accel * STEP)
            at = at + v * STEP
            both, own, seen = both + at * moved[k], own + at * at, seen + moved[k] ** 2
    px = both / np.maximum(own, 1e-9)
    error = np.sqrt(np.maximum(seen - px * both, 0.0) / (len(CLOCK) * len(turns))) / np.maximum(px, 1e-9)
    i = int(np.argmin(error))
    return min(speed[i], ESP32[0]), min(accel[i], ESP32[1]), error[i], px[i]


def friction(test, eye, px):
    """Creeps to and fro. -> deg the command has to turn back until the base follows by 1 deg, less that one"""
    test.go_all(POSE, 25)
    out = []
    for angle in (8, -8, 8, -8, 8):
        test.wait(0.7)
        start, told, first = time.time(), [], test.arm.q[0]
        test.go(0, angle, CREEP, told)
        t, v = eye.since(start)
        moved = np.abs(np.cumsum(v * np.diff(t, prepend=start))) / px
        at, law = np.array(told).T
        i = int(np.argmax(moved > 1.0))
        out.append(abs(np.interp(t[i], at, law) - first) - 1.0 - 0.1 * CREEP if i else abs(angle - first))
    return max(float(np.median(out[1:])), 0.0)           # not the first one: nobody knows how it stood before


def measure(test, eye):
    """-> the turns of the base alone and with other servos running, too: {way: [turn, ...]}, or None"""
    alone, loaded = {w: [] for w in WAYS}, []
    for way, load in [(w, False) for w in WAYS] + [(max(WAYS), True)] * 2:
        test.go(0, -way / 2, 10)       # to where these turns begin
        test.wait(1.0)
        for angle in (way / 2, -way / 2):
            found = turn(test, eye, angle, load)
            print(f"      quay {way} độ{', các servo khác cùng chạy' if load else ''}: "
                  + (f"{found[0]:.1f} giây" if found else "không đo được"))
            if found:
                (loaded if load else alone[way]).append(found)
        if not any(alone.values()):
            return None                # an empty table: do not go on for minutes
    return (alone, loaded) if all(alone.values()) and loaded else None


def table(turns, px):
    """What the ESP32 told the servo and what the base did, on average"""
    told, real = (np.mean([t[i] for t in turns], axis=0) for i in (1, 2))
    at = np.arange(0.25, max(t[0] for t in turns) + 0.25, 0.25)
    for name, row, form in (("giây", at, "5.2f"), ("ESP32 ra lệnh", np.interp(at, CLOCK, told), "5.0f"),
                            ("đế thật", np.interp(at, CLOCK, real / px), "5.0f")):
        print(f"  {name:14s}" + "".join(f"{x:{form}}" for x in row))


def esp32_slow(esp32_s):
    """Did the ESP32 itself take too long for the longest way?"""
    return esp32_s > 1.3 * (max(WAYS) / ESP32[0] + ESP32[0] / ESP32[1])


def verdict(alone, loaded, stuck, esp32_s):
    """deg/s of the base alone and while other servos run, too, its friction or play (deg) and how long the ESP32 took
    for the longest way (s). -> lines to print"""
    if esp32_slow(esp32_s):
        return [f"ESP32 ra lệnh quá chậm ({esp32_s:.1f} giây cho {max(WAYS)} độ), không phải do đế: nạp lại firmware rồi "
                "chạy lại bài này."]
    if loaded < 0.75 * alone:
        return ["SỤT ÁP: các servo khác cùng chạy thì đế chậm hẳn, tức là nguồn 5 V hoặc dây nguồn yếu.",
                "Chạy ./scripts/test_power.sh để đo, thêm dây to 1-1.5 mm2 cho cả V và G, nguồn cần từ 10 A."]
    if alone >= GOOD * ESP32[0] and stuck < STUCK:
        return ["Đế khỏe, quay đủ nhanh cả khi các servo khác cùng chạy."]
    out = ["Các servo khác cùng chạy mà đế không chậm thêm: không phải do chúng làm sụt áp."]
    if stuck >= STUCK:
        out.append(f"ĐẾ BỊ KẸT hoặc LỎNG: đổi chiều thì lệnh phải đi trước {stuck:.0f} độ đế mới nhúc nhích.")
    if alone < GOOD * ESP32[0]:
        out.append("ĐẾ YẾU: quay một mình cũng chậm.")
    return out + ["Làm lần lượt, mỗi bước xong chạy lại bài này. Bước 1: tắt nguồn 5 V, xoay đế bằng tay. Nặng thì nới "
                  "ốc đế, gỡ dây bị vướng; lỏng thì siết vít giữa horn.",
                  "Bước 2: ./scripts/test_power.sh, đo V-G lúc đế đang quay, phải từ 4.8 V trở lên.",
                  "Bước 3: cả hai đều tốt thì thay servo đế."]


def settings(speed, accel, loaded):
    """deg/s and deg/s^2 for ibvs.yaml: what the base still does while other servos run, too"""
    return [max(x * loaded / speed, least) for x, least in zip((speed, accel), LEAST)]


def save(speed, accel):
    """The base is the first number of servo_speed and servo_accel in ibvs.yaml"""
    text = SETTINGS.read_text()
    for name, value in (("servo_speed", speed), ("servo_accel", accel)):
        text, n = re.subn(rf"(?m)^(\s*{name}: \[)[\d.]+", rf"\g<1>{value:.1f}", text)
        if n != 1:
            raise SystemExit(f"!! Không tìm thấy dòng {name} trong {SETTINGS}")
    SETTINGS.write_text(text)


def main(arm, eye):
    version = arm.ask_version()        # and waits until the first state has arrived
    if arm.state is None:
        raise SystemExit("!! ESP32 không trả lời: cắm lại cáp USB rồi chạy lại.")
    newest = int(re.search(r"VERSION = (\d+)", FIRMWARE.read_text()).group(1))
    if version is not None and version < newest:
        raise SystemExit(f"!! ESP32 đang chạy firmware cũ (bản {version}, mới nhất là {newest}). Nạp firmware trước "
                         "(./scripts/flash.sh hoặc nút Upload của PlatformIO) rồi chạy lại.")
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
    if found:
        alone, others = found
        print("      quay chậm qua lại để đo ma sát")
        speed, accel, error, px = fit([t for turns in alone.values() for t in turns])
        stuck = friction(test, eye, px)
    test.go(0, 0.0, 10)
    test.go_all([0.0] * 5, 25)
    print("\n=== KẾT QUẢ, chụp màn hình từ đây ===")
    if not found:
        raise SystemExit("Không đo được: camera thấy quá ít chi tiết. Thêm đèn, đặt thêm vài vật lên bàn rồi chạy lại.")
    long = alone[max(WAYS)]
    later = np.median([t[0] for t in others]) - np.median([t[0] for t in long])
    loaded = speed * float(np.clip(1 - later / LOAD_S, 0.2, 1.0))
    esp32_s = float(np.median([CLOCK[np.argmax(t[1] > 0.98 * t[1].max())] for t in long]))
    print(f"Firmware trên ESP32: bản {'?' if version is None else version} (mới nhất là {newest}). Quay {max(WAYS)} độ, góc tại từng thời điểm:")
    table(long, px)
    print(f"Đế quay nhanh nhất {speed:.0f} độ/giây, tăng tốc {accel:.0f} độ/giây² (ESP32 cho phép {ESP32[0]} và "
          f"{ESP32[1]}), sai số {error:.1f} độ")
    print(f"Các servo khác cùng chạy: {loaded:.0f} độ/giây. Đổi chiều: lệnh đi trước {stuck:.1f} độ đế mới theo")
    print("KẾT LUẬN")
    for line in verdict(speed, loaded, stuck, esp32_s):
        print("- " + line)
    if esp32_slow(esp32_s):
        print("Chưa ghi gì vào ibvs.yaml: đây là tốc độ của ESP32, chưa phải của đế.")
    else:
        numbers = settings(speed, accel, loaded)
        save(*numbers)
        print("Đã ghi {:.0f} và {:.0f} vào ibvs.yaml, start.sh dùng luôn.".format(*numbers))
    LOG.parent.mkdir(exist_ok=True)
    rows = [(way, i, t, a, b / px) for way, turns in alone.items() for i, x in enumerate(turns)
            for t, a, b in zip(CLOCK, x[1], x[2])]
    np.savetxt(LOG, rows, "%.2f", ",", header="way_deg,turn,time_s,esp32_deg,base_deg", comments="")
    print("Tay đang đứng thẳng: đỡ tay trước khi tắt nguồn 5 V.")


if __name__ == "__main__":
    camera = Eye(sys.argv[2])
    try:
        main(Arm(sys.argv[1]), camera)
    except (KeyboardInterrupt, EOFError):
        print("\nĐã dừng. Tay giữ nguyên tư thế: đỡ tay trước khi tắt nguồn 5 V.")
    finally:
        camera.close()
