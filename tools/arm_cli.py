#!/usr/bin/env python3
"""Interactive test for the ESP32 arm firmware over USB or WiFi (no ROS needed).

  pip install pyserial
  python3 tools/arm_cli.py /dev/ttyUSB0        # Windows: COM5
  python3 tools/arm_cli.py 192.168.4.1         # over WiFi, the laptop has joined "robot-arm"

Commands (angles in DEGREES relative to the zero pose, joint index 1..6, 6 = gripper):
  zero            all joints -> 0 (servo 90 deg by default config)
  <i> <deg>       move one joint, e.g. "2 20"
  all <d1..d6>    set all 6 joints, e.g. "all 0 10 20 0 0 30"
  r               print last ultrasonic range
  s               print last state from ESP32
  sweep <i>       slowly move joint i -30..+30 deg and back (checks direction)
  relax           cut PWM, servos go limp (support the arm by hand first!)
  q               quit

Calibration (writes firmware/esp32_arm_controller/include/config.h, then press Upload):
  show            print the servo table from config.h and the current servo angles
  setzero <i>     the CURRENT position of joint i becomes its zero pose (i = 1..5)
  flip <i>        reverse the + direction of joint i
  widen <i>       allow the full servo range 0..180 deg for joint i (1..6) before searching
  scale <i> <cmd> <real>   joint i turned <real> deg when commanded <cmd> deg (measure with a
                  phone level): rescale its pulse range so commands match real angles (i = 1..5)
  open / close    gripper: mark the current position as fully open / just closed;
                  after both, zero/min/max/dir of the gripper are written
  Changes take effect only after Upload (firmware). Quit this tool before uploading.
"""
import math
import re
import sys
import threading
import time
from pathlib import Path

import serial

from wifi_link import WifiLink

N = 6
NAMES = ["J1 base", "J2 shoulder", "J3 elbow", "J4 wrist roll", "J5 wrist pitch", "gripper"]


CONFIG = Path(__file__).resolve().parent.parent / "firmware/esp32_arm_controller/include/config.h"
ROW = re.compile(
    r"^(\s*\{\s*)(\d+),\s*(-?[\d.]+)f,\s*(-?[\d.]+)f,\s*(-?[\d.]+)f,\s*(-?[\d.]+)f,"
    r"\s*(\d+),\s*(\d+),\s*([\d.]+)f\s*\},(.*)$")


class Config:
    """Read/write the SERVOS[] table in config.h (one row per joint, in order)."""

    def __init__(self, path=CONFIG):
        self.path = path
        self.lines = path.read_text().splitlines()
        self.idx = [i for i, ln in enumerate(self.lines) if ROW.match(ln)]
        if len(self.idx) != N:
            raise RuntimeError(f"expected {N} servo rows in {path}, found {len(self.idx)}")
        self.rows = []
        for i in self.idx:
            m = ROW.match(self.lines[i])
            self.rows.append({
                "pre": m.group(1), "pin": int(m.group(2)), "zero": float(m.group(3)),
                "dir": float(m.group(4)), "min": float(m.group(5)), "max": float(m.group(6)),
                "min_us": int(m.group(7)), "max_us": int(m.group(8)), "speed": float(m.group(9)),
                "post": m.group(10)})

    def servo_deg(self, j, joint_deg):
        r = self.rows[j]
        return min(max(r["zero"] + r["dir"] * joint_deg, r["min"]), r["max"])

    def save(self):
        for i, r in zip(self.idx, self.rows):
            self.lines[i] = (f"{r['pre']}{r['pin']}, {r['zero']:5.1f}f, {r['dir']:4.1f}f, "
                             f"{r['min']:5.1f}f, {r['max']:5.1f}f, {r['min_us']}, {r['max_us']}, "
                             f"{r['speed']:5.1f}f }},{r['post']}")
        self.path.write_text("\n".join(self.lines) + "\n")

    def show(self, q):
        print(" joint            pin  zero   dir   min    max  | now: joint deg -> servo deg")
        for j, r in enumerate(self.rows):
            print(f" {NAMES[j]:15s} {r['pin']:3d} {r['zero']:6.1f} {r['dir']:4.0f} {r['min']:6.1f} "
                  f"{r['max']:6.1f}  | {q[j]:6.1f} -> {self.servo_deg(j, q[j]):6.1f}")


class Arm:
    def __init__(self, port):
        if port.count(".") == 3:
            self.ser = WifiLink(port)
        else:
            self.ser = serial.Serial(port, 115200, timeout=0.1)
            time.sleep(2.0)  # ESP32 resets on open
            self.ser.reset_input_buffer()
        self.q = [0.0] * N
        self.state = None
        self.range = None
        self.version = None  # of the program on the ESP32; None = no answer, 0 = older than version 3
        self.running = True
        self.lock = threading.Lock()
        self.active = False  # keep-alive only after the first command
        threading.Thread(target=self._rx, daemon=True).start()
        threading.Thread(target=self._keepalive, daemon=True).start()

    def _keepalive(self):
        # firmware watchdog freezes the arm if no J arrives for 0.5 s
        while self.running:
            if self.active:
                self.send()
            time.sleep(0.1)

    def _rx(self):
        buf = b""
        while self.running:
            buf += self.ser.read(256)
            while b"\n" in buf:
                line, buf = buf.split(b"\n", 1)
                text = line.decode(errors="ignore").strip()
                try:
                    if text.startswith("S,"):
                        self.state = [math.degrees(float(v)) for v in text[2:].split(",")]
                    elif text.startswith("R,"):
                        self.range = float(text[2:])
                    elif text.startswith("K"):
                        self.version = int(text[2:] or 0)
                except ValueError:
                    pass

    def send(self):
        cmd = "J," + ",".join(f"{math.radians(d):.4f}" for d in self.q) + "\n"
        with self.lock:
            # E: leave HOLD / re-attach servos; without it J lines are ignored after robot_real.sh was
            # stopped (it sends H). Every time, because WiFi may lose one.
            self.ser.write(b"E\n" + cmd.encode())
        self.active = True

    def ask_version(self):
        for _ in range(8):  # WiFi: a program that was just closed still has the ESP32 for 1 s
            with self.lock:
                self.ser.write(b"P\n")
            time.sleep(0.3)
            if self.version is not None:
                break
        return self.version

    def relax(self):
        self.active = False
        with self.lock:
            self.ser.write(b"D\n")


def main():
    if len(sys.argv) < 2:
        print(__doc__)
        sys.exit(1)
    arm = Arm(sys.argv[1])
    cfg = Config()
    grip = {}
    print(__doc__)
    print("firmware:", arm.ask_version(), "state:", arm.state, "range:", arm.range)
    if arm.state is None:
        print("!! no 'S,' lines received: check port / baud / firmware")
    try:
        while True:
            parts = input("arm> ").split()
            if not parts:
                continue
            c = parts[0]
            if c == "q":
                break
            elif c == "zero":
                arm.q = [0.0] * N
                arm.send()
            elif c == "all" and len(parts) == N + 1:
                arm.q = [float(v) for v in parts[1:]]
                arm.send()
            elif c == "show":
                cfg.show(arm.q)
            elif c in ("setzero", "flip", "widen") and len(parts) == 2 and parts[1].isdigit() \
                    and 1 <= int(parts[1]) <= (6 if c == "widen" else 5):
                j = int(parts[1]) - 1
                r = cfg.rows[j]
                if c == "setzero":
                    new = cfg.servo_deg(j, arm.q[j])
                    r["zero"] = new
                    msg = f"{NAMES[j]}: zero_deg = {new:.1f}"
                    if new < 30 or new > 150:
                        msg += ("  !! close to the end of the servo range: this joint will only move"
                                " far to one side. Consider re-mounting the horn (method B).")
                elif c == "flip":
                    r["dir"] = -r["dir"]
                    msg = f"{NAMES[j]}: dir = {r['dir']:.0f}"
                else:
                    r["min"], r["max"] = 0.0, 180.0
                    msg = f"{NAMES[j]}: range 0..180 deg"
                cfg.save()
                print(msg + "  (saved to config.h; press Upload after calibrating)")
            elif c == "scale" and len(parts) == 4 and parts[1].isdigit() and 1 <= int(parts[1]) <= 5:
                j = int(parts[1]) - 1
                cmd, real = float(parts[2]), float(parts[3])
                if abs(cmd) < 20 or real * cmd <= 0:
                    print("use a command of at least 20 deg, real measured in the same direction")
                    continue
                k = real / cmd  # real deg per commanded deg
                r = cfg.rows[j]
                span = r["max_us"] - r["min_us"]
                us0 = r["min_us"] + span * r["zero"] / 180.0      # pulse at the zero pose: kept
                lim_us = [r["min_us"] + span * r[n] / 180.0 for n in ("min", "max")]  # kept too
                new_span = span / k
                r["min_us"] = int(round(us0 - new_span * r["zero"] / 180.0))
                r["max_us"] = int(round(r["min_us"] + new_span))
                ns = r["max_us"] - r["min_us"]
                r["min"], r["max"] = [max(0.0, min(180.0, (u - r["min_us"]) * 180.0 / ns)) for u in lim_us]
                cfg.save()
                lo = (r["min"] - r["zero"]) * r["dir"]
                hi = (r["max"] - r["zero"]) * r["dir"]
                print(f"{NAMES[j]}: x{k:.3f} -> pulses {r['min_us']}..{r['max_us']} us, servo range "
                      f"{r['min']:.1f}..{r['max']:.1f}; joint limits now {min(lo, hi):.1f}..{max(lo, hi):.1f} deg"
                      "  (saved; press Upload, then copy these limits into arm.urdf.xacro)")
            elif c in ("open", "close"):
                grip[c] = cfg.servo_deg(5, arm.q[5])
                print(f"gripper {c} = servo {grip[c]:.1f} deg")
                if "open" in grip and "close" in grip:
                    o, cl = grip["open"], grip["close"]
                    if abs(o - cl) < 5:
                        print("!! open and close are almost the same angle, not saved")
                    else:
                        r = cfg.rows[5]
                        r["zero"], r["dir"] = o, (1.0 if cl > o else -1.0)
                        r["min"], r["max"] = min(o, cl), max(o, cl)
                        cfg.save()
                        print(f"gripper saved: zero={o:.1f} dir={r['dir']:.0f} range {r['min']:.1f}..{r['max']:.1f}"
                              "  -> press Upload; then '6 0' = open, '6 <max>' = close")
            elif c == "relax":
                arm.relax()
                print("servos limp; any move command re-enables them")
            elif c == "r":
                print(f"range = {arm.range} m")
            elif c == "s":
                print("state (deg):", [f"{v:.1f}" for v in arm.state or []])
            elif c == "sweep" and len(parts) == 2:
                i = int(parts[1]) - 1
                print(f"sweeping {NAMES[i]}: + = should match RViz positive direction")
                for d in list(range(0, 31, 2)) + list(range(30, -31, -2)) + list(range(-30, 1, 2)):
                    arm.q[i] = float(d)
                    arm.send()
                    time.sleep(0.05)
            elif len(parts) == 2 and c.isdigit() and 1 <= int(c) <= N:
                arm.q[int(c) - 1] = float(parts[1])
                arm.send()
                print(f"{NAMES[int(c) - 1]} -> {parts[1]} deg")
            else:
                print("?  (see help above)")
    except (KeyboardInterrupt, EOFError):
        pass
    arm.running = False


if __name__ == "__main__":
    main()
