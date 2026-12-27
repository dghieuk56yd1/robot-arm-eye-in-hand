#!/usr/bin/env python3
"""Does the arm jerk because of a servo, a wire or the 5 V supply, or because of the camera part?
Moves one joint after another without ROS, camera or YOLO; the user presses Enter at every jerk.

  ./scripts/test_servo.sh        (close start.sh first)
"""
import re
import sys
import threading
import time
from pathlib import Path

from arm_cli import Arm

JOINTS = ["Khớp 1 (đế)", "Khớp 2 (vai)", "Khớp 3 (khuỷu)", "Khớp 4 (xoay cổ tay)", "Khớp 5 (gập cổ tay)"]
PINS = ["D13", "D14", "D27", "D26", "D25"]
RANGE = [(-35, 35), (-15, 25), (0, 60), (-40, 40), (0, 50)]    # deg from the upright pose: far from the table
SLOW, FAST = 12, 40                                            # deg/s
STILL_S = 20
REACTION = 0.4                                                 # s between a jerk and the key
FIRMWARE = Path(__file__).resolve().parent.parent / "firmware/esp32_arm_controller/src/main.cpp"


def verdict(still, touched, moving, together):
    """still, touched, together: number of jerks while the command stood still / while touching the plugs /
    while all joints moved at once. moving: per joint the angles (deg) at which it jerked. -> lines to print"""
    out = []
    if touched > still:
        out.append("Lay giắc thì giật: giắc hoặc dây lỏng. Cắm lại thật chặt, vẫn bị thì thay dây nối.")
    if still:
        out.append("Lệnh đứng yên mà tay vẫn tự giật: do servo, dây hoặc nguồn 5 V, không phải do code hay camera.")
    bad = [i for i, a in enumerate(moving) if a]
    if len(bad) >= 3:
        out.append("Nhiều khớp cùng giật: nguồn 5 V yếu. Đo V-G trên bo lúc tay đang chạy, phải từ 4.8 V trở lên.")
    elif together and not bad:
        out.append("Từng khớp thì êm, cả tay cùng chạy mới giật: nguồn 5 V yếu hoặc dây nguồn nhỏ. "
                   "Đo V-G trên bo lúc tay đang chạy, phải từ 4.8 V trở lên.")
    else:
        for i in bad:
            a = moving[i]
            if len(a) >= 2 and max(a) - min(a) <= 15:
                out.append(f"{JOINTS[i]} luôn giật quanh góc {round(sum(a) / len(a))} độ: nhiều khả năng servo mòn "
                           "ở góc đó, thay servo này.")
            else:
                out.append(f"{JOINTS[i]} giật khi quay: siết vít giữa horn, cắm lại giắc {PINS[i]}. "
                           "Vẫn bị thì thay servo này.")
    return out or ["Servo, dây và nguồn đều chạy tốt trong bài thử này. Nếu start.sh vẫn giật: mỗi lần giật bấm Enter "
                   "ở cửa sổ đó, Ctrl+C rồi đọc dòng KẾT LUẬN."]


class Test:
    def __init__(self, arm):
        self.arm, self.keys = arm, []
        threading.Thread(target=self.listen, daemon=True).start()

    def listen(self):
        for _ in sys.stdin:
            self.keys.append(time.time())

    def wait(self, seconds, history=None, joint=0):
        end = time.time() + seconds
        while time.time() < end:
            self.arm.send()
            if history is not None and self.arm.state:
                history.append((time.time(), self.arm.state[joint]))
            time.sleep(0.02)

    def go(self, joint, angle, speed, history=None):
        while abs(angle - self.arm.q[joint]) > 1e-6:
            step = max(-speed * 0.02, min(speed * 0.02, angle - self.arm.q[joint]))
            self.arm.q[joint] += step
            self.wait(0.0195, history, joint)

    def go_all(self, goal, speed):
        """All five joints at once, the longest way at `speed`."""
        start = self.arm.q[:5]
        n = max(int(max(abs(g - s) for g, s in zip(goal, start)) / (speed * 0.02)), 1)
        for k in range(1, n + 1):
            self.arm.q[:5] = [s + (g - s) * k / n for g, s in zip(goal, start)]
            self.wait(0.0195)

    def jerks(self, since):
        """Enter presses since then, minus a moment for the user to react"""
        self.wait(REACTION)
        return [t - REACTION for t in self.keys if t - REACTION >= since - 0.2]

    def stand(self, seconds):
        start = time.time()
        self.wait(seconds)
        n = len(self.jerks(start))
        print(f"      giật {n} lần")
        return n

    def together(self):
        start = time.time()
        for end in (1, 0, 1, 0):
            self.go_all([r[end] for r in RANGE], FAST)
        self.go_all([0.0] * 5, FAST)
        n = len(self.jerks(start))
        print(f"      giật {n} lần")
        return n

    def move(self, joint):
        start, history = time.time(), []
        lo, hi = RANGE[joint]
        for speed in (SLOW, FAST, FAST):
            for angle in (hi, lo, 0):
                self.go(joint, angle, speed, history)
            self.wait(0.7, history, joint)
        out = [round(min(history, key=lambda h: abs(h[0] - t))[1]) for t in self.jerks(start)]
        print(f"      giật {len(out)} lần" + (f", ở góc {', '.join(map(str, out))} độ" if out else ""))
        return out


def main():
    arm = Arm(sys.argv[1])
    newest = int(re.search(r"VERSION = (\d+)", FIRMWARE.read_text()).group(1))
    version = arm.ask_version()
    if arm.state is None:
        raise SystemExit("!! ESP32 không trả lời: cắm lại cáp USB rồi chạy lại.")
    program = f"bản {version} (mới nhất)" if version == newest else "BẢN CŨ, chạy ./scripts/flash.sh để nạp bản mới"
    print(f"""
=== Thử từng servo, khoảng 2 phút, không dùng camera ===
Firmware trên ESP32: {program}
Dọn đồ quanh tay robot, đỡ tay lúc bắt đầu. Có gì bất thường thì tắt nguồn 5 V. Ctrl+C: dừng.
Nhìn cánh tay. Mỗi lần thấy nó GIẬT hoặc VĂNG thì bấm Enter ngay.
Rung nhẹ khi quay chậm là bình thường, không cần bấm.""")
    input("Bấm Enter để bắt đầu: ")
    test = Test(arm)
    arm.q = list(arm.state)
    for i in (1, 2, 4, 3, 0, 5):                               # upright first, then turn the base
        test.go(i, 0.0, 25)
    test.wait(1.5)
    print(f"[1/8] Đứng yên {STILL_S} giây, đừng chạm vào tay robot")
    still = test.stand(STILL_S)
    print(f"[2/8] Vẫn đứng yên {STILL_S} giây: lay nhẹ từng giắc servo trên bo ESP32")
    touched = test.stand(STILL_S)
    moving = []
    for i, name in enumerate(JOINTS):
        print(f"[{i + 3}/8] {name}: quay chậm rồi quay nhanh")
        moving.append(test.move(i))
    print("[8/8] Cả 5 khớp cùng chạy: thử sức nguồn 5 V")
    together = test.together()
    print("\n=== KẾT QUẢ, chụp màn hình từ đây ===")
    print(f"Firmware ESP32: {program}")
    print(f"Đứng yên: {still} lần giật. Lay giắc: {touched} lần giật.")
    for name, a in zip(JOINTS, moving):
        print(f"{name}: {len(a)} lần giật" + (f", ở góc {', '.join(map(str, a))} độ" if a else ""))
    print(f"Cả 5 khớp cùng chạy: {together} lần giật")
    print("KẾT LUẬN")
    for line in verdict(still, touched, moving, together):
        print("- " + line)


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        print("\nĐã dừng. Tay giữ nguyên tư thế: đỡ tay trước khi tắt nguồn 5 V.")
