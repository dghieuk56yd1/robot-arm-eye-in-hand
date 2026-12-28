"""Why did the arm jerk? The user presses Enter at every jerk; this looks at what the arm was told to do just
before that and what happened to the target, and sums it up in one line at the end (numpy only, no ROS here)."""
from collections import Counter, deque

import numpy as np

WINDOW = (2.0, 0.15)        # s before the key in which the jerk happened (somebody needs a moment to react)
KICK = 0.035                # m/s: more than this change of the camera's speed from one 0.1 s to the next is a jerk
REACH = np.array([0.25, 0.30, 0.20, 0.05, 0.10])      # m from J1..J5 to the camera, about

CAUSES = {                  # most likely one first
    "pc": "máy tính bị khựng",
    "place": "khung nhảy sang chỗ khác",
    "name": "đổi sang vật khác",
    "lost": "mất vật",
    "found": "vừa thấy lại vật",
    "fast": "vật đi nhanh",
    "move": "tay tăng hoặc giảm tốc để bám vật",
    "smooth": "lệnh vẫn êm",
}
ADVICE = {
    "pc": "Tắt bớt chương trình khác, cắm sạc laptop.",
    "smooth": "Lệnh gửi xuống ESP32 lúc đó vẫn êm: do servo, dây hoặc nguồn 5 V.",
    "fast": "Đưa vật chậm hơn, hoặc chạy êm hơn: SPEED=0.6 ./scripts/start.sh",
    "move": "Chạy êm hơn: SPEED=0.6 ./scripts/start.sh",
}
SEEING = "YOLO nhận chập chờn: thêm đèn, quay video đúng cảnh đó rồi train lại (README mục 4)."
TOO_FAST = ("Vật hay ra khỏi hình: đưa chậm hơn. Vật nằm yên mà vẫn vậy thì đế quay không kịp lệnh: "
            "tắt start.sh, chạy ./scripts/test_base.sh để đo đế.")


class JerkLog:
    def __init__(self, start: float):
        self.start = self.last = start
        self.moves = deque(maxlen=150)             # (time, joint positions in rad, object speed) of the last 5 s
        self.events = deque(maxlen=60)             # (time, cause)
        self.count = Counter()                     # how often each cause came up, with or without a jerk
        self.keys = []                             # (time, cause) of every jerk
        self.looking = self.seen = 0.0             # s that the arm watched for an object, s that it saw it
        self.ran_off = self.missed = 0             # why a followed object got lost: left the picture, YOLO missed it

    def event(self, t: float, cause: str):
        self.events.append((t, cause))
        self.count[cause] += 1

    def lost(self, t: float, ran_off=None):
        """The object is gone. `ran_off`: it left the picture, None: does not matter (not following)."""
        self.event(t, "lost")
        if ran_off is not None:
            self.ran_off, self.missed = self.ran_off + ran_off, self.missed + (not ran_off)

    def step(self, t: float, q, object_speed: float = 0.0, seen=None):
        """Every control step. `q`: joint positions, `seen`: None while the arm does not look for an object."""
        dt, self.last = t - self.last, t
        if len(self.moves) and dt > 0.15:          # should be 0.033
            self.event(t, "pc")
        self.moves.append((t, np.array(q, dtype=float), object_speed))
        if seen is not None and dt < 1.0:
            self.looking += dt
            self.seen += dt * bool(seen)

    def kick(self, t0: float, t1: float) -> float:
        """Biggest change of the camera's speed (m/s) from one 0.1 s to the next, told to the arm in t0..t1."""
        m = [(t, q) for t, q, _ in self.moves if t0 - 0.2 <= t <= t1]
        if len(m) < 3 or m[-1][0] - m[0][0] < 0.2:
            return 0.0
        t, q = np.array([a for a, _ in m]), np.array([b for _, b in m])
        at = np.arange(t[0], t[-1], 0.02)
        way = np.stack([np.interp(at, t, x) for x in q.T], axis=1) * REACH
        speed = (way[5:] - way[:-5]) / 0.1
        return float(np.linalg.norm(speed[5:] - speed[:-5], axis=1).max())

    def key(self, t: float) -> str:
        """The user saw a jerk just now. -> its cause"""
        t0, t1 = t - WINDOW[0], t - WINDOW[1]
        recent = {c for s, c in self.events if t0 <= s <= t1}
        kick = self.kick(t0, t1)
        cause = next((c for c in CAUSES if c in recent), None)
        if cause != "pc" and kick < KICK:
            cause = "smooth"                       # whatever happened, the arm was not told to jerk
        elif cause is None:
            fast = max((s for u, _, s in self.moves if t0 <= u <= t1), default=0.0) > 0.12
            cause = "fast" if fast else "move"
        self.keys.append((t, cause))
        return f"giật lần {len(self.keys)}: {CAUSES[cause]} (lệnh đổi tốc độ {kick * 100:.0f} cm/s)"

    def summary(self) -> str:
        n = Counter(c for _, c in self.keys).most_common()
        jerks = " + ".join(f"{k} {CAUSES[c]}" for c, k in n) if n else "không bấm Enter lần nào"
        why = f" ({self.ran_off} lần chạy ra khỏi hình, {self.missed} lần YOLO không nhận ra)"
        out = (f"KẾT LUẬN: {len(self.keys)} lần giật = {jerks} | chạy {self.last - self.start:.0f} giây, thấy vật "
               f"{100 * self.seen / max(self.looking, 1e-6):.0f}%, mất vật {self.count['lost']} lần{why if self.ran_off + self.missed else ''}, khung nhảy "
               f"{self.count['place'] + self.count['name']} lần, máy khựng {self.count['pc']} lần")
        if n:
            out = f"Nên làm: {ADVICE.get(n[0][0], SEEING)}\n{out}"
        elif self.ran_off + self.missed > 2:
            out = f"Nên làm: {TOO_FAST if self.ran_off > self.missed else SEEING}\n{out}"
        return out
