#!/usr/bin/env python3
"""Is the 5 V supply strong enough? Moves 1 servo, then the 3 big ones, then all 5 at once; the user reads the
lowest voltage between V and G on the board and types it in. No ROS, camera or YOLO.

  ./scripts/test_power.sh        (close start.sh first)
"""
import sys

from arm_cli import Arm
from test_servo import Test

# deg from the upright pose. All at their limit together the finger tips are still 27 cm above the table
LOW, HIGH = [-30, -15, 0, -40, 0], [30, 15, 45, 40, 30]
SPEED = 40                 # deg/s, about as fast as start.sh moves the arm
SECONDS = 18               # per stage
STAGES = [("Đứng yên", []), ("1 servo lớn: trục 1", [0]), ("3 servo lớn: trục 1, 2, 3", [0, 1, 2]),
          ("Cả 5 servo: trục 1 đến 5", [0, 1, 2, 3, 4])]
GOOD, LEAST = 4.8, 4.5     # V


def verdict(volts):
    """volts: lowest voltage per stage, None = not measured. -> lines to print"""
    still, *moving = volts
    known = [v for v in moving if v is not None]
    if not known:
        return ["Chưa nhập số đo nào lúc tay chạy, chưa kết luận được."]
    if still is not None and still < 4.9:
        return [f"Đứng yên đã chỉ còn {still:.2f} V: chỉnh nguồn lên 5.0-5.2 V (núm V ADJ) hoặc xem lại dây nguồn."]
    if min(known) >= GOOD:
        return ["Nguồn và dây nguồn tốt. Nếu tay vẫn giật: xem giắc, dây tín hiệu, servo (./scripts/test_servo.sh)."]
    first = next(name for (name, _), v in zip(STAGES[1:], moving) if v is not None and v < GOOD)
    return [f"SỤT ÁP{' NẶNG' if min(known) < LEAST else ''}, bắt đầu từ mức: {first}.",
            "Đo lại ngay ở đầu ra bộ nguồn: ở đó cũng tụt thì bộ nguồn yếu (cần 5 V, từ 10 A);",
            "ở đó vẫn 5 V thì do dây: thêm dây to 1-1.5 mm2 cho cả V và G, siết lại cầu đấu."]


def ask(question):
    while True:
        text = input(question).strip().lower().replace(",", ".").rstrip("v ")
        if not text:
            return None
        try:
            volts = float(text)
        except ValueError:
            volts = 0.0
        if 2.0 <= volts <= 8.0:
            return volts
        print("      Nhập số vôn, ví dụ 4.75 (bỏ trống nếu không đo được)")


def main(seconds=SECONDS):
    arm = Arm(sys.argv[1])
    arm.ask_version()              # waits until the first state has arrived
    if arm.state is None:
        raise SystemExit("!! ESP32 không trả lời: cắm lại cáp USB rồi chạy lại.")
    print(f"""
=== Thử nguồn 5 V: 1 servo, 3 servo, rồi 5 servo cùng chạy ===
Dọn đồ quanh tay robot, đỡ tay lúc bắt đầu. Có gì bất thường thì tắt nguồn 5 V. Ctrl+C: dừng.
Kẹp que đo vào hàng V và G trên bo (đừng để hai que chạm nhau), nấc đo V một chiều (DC), bật MIN nếu có.
Mỗi mức kéo dài {seconds} giây: nhớ số THẤP NHẤT rồi nhập vào.""")
    input("Bấm Enter để bắt đầu: ")
    arm.q = list(arm.state)
    test = Test.__new__(Test)      # only its movements: the keyboard is needed for the voltages here
    test.arm, test.keys = arm, []
    home = [0.0] * 5
    for i in (1, 2, 4, 3, 0):      # upright first, then turn the base
        test.go(i, 0.0, 25)
    test.wait(1.5)
    volts = []
    for k, (name, joints) in enumerate(STAGES, 1):
        input(f"\n[{k}/{len(STAGES)}] {name}, {seconds} giây. Bấm Enter để chạy: ")
        if joints:
            low, high = ([x[i] if i in joints else 0.0 for i in range(5)] for x in (LOW, HIGH))
            stroke = max(b - a for a, b in zip(low, high)) / SPEED
            for _ in range(max(round(seconds / stroke / 2), 1)):
                test.go_all(high, SPEED)
                test.go_all(low, SPEED)
            test.go_all(home, SPEED)
            test.wait(0.5)
        else:
            test.wait(seconds)
        volts.append(ask("      Số V thấp nhất vừa thấy: "))
    print("\n=== KẾT QUẢ, chụp màn hình từ đây ===")
    for (name, _), v in zip(STAGES, volts):
        mark = "" if v is None else "tốt" if v >= GOOD else "SỤT ÁP" if v >= LEAST else "SỤT NẶNG"
        print(f"{name}: {'không đo' if v is None else f'{v:.2f} V'}  {mark}")
    print("KẾT LUẬN")
    for line in verdict(volts):
        print("- " + line)
    print("Tay đang đứng thẳng: đỡ tay trước khi tắt nguồn 5 V.")


if __name__ == "__main__":
    try:
        main()
    except (KeyboardInterrupt, EOFError):
        print("\nĐã dừng. Tay giữ nguyên tư thế: đỡ tay trước khi tắt nguồn 5 V.")
