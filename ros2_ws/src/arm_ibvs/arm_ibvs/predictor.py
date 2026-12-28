"""Neural network that guesses where a moving object is going to be (numpy only, no ROS here).

What the arm sees is about 0.1 s old and the servos need time as well, so it must aim at where the object WILL
be. The Kalman filter in speed.py goes straight on at the last speed and shoots past the object whenever a hand
slows down, stops or turns. This network, a GRU (relative of the LSTM: it reads the places one after another and
remembers what matters), has learned from examples how hands move things and corrects the Kalman filter.
Trained by tools/train_predictor.py, which writes config/predictor.npz. About 0.05 ms per step on any laptop."""
from collections import deque

import numpy as np

LIMIT = 0.05                    # m: the Kalman filter is never corrected by more than this
AHEAD = 0.5                     # s: as far ahead as it has been trained


def features(step, dt: float, surprise, vel) -> np.ndarray:
    """What the network is told about a new picture. step: how far the object came since the last picture (m),
    dt: how long that took (s), surprise: measured minus expected place (m), vel: speed from the filter (m/s)."""
    x = np.concatenate([np.asarray(step) / 0.02, [dt / 0.06 - 1.0], np.asarray(surprise) / 0.01, np.asarray(vel) / 0.15])
    return np.clip(x, -5.0, 5.0)


def sigmoid(x):
    return 1.0 / (1.0 + np.exp(-x))


class Predictor:
    def __init__(self, weights):
        """weights: path of the .npz file, or a dict with the same arrays"""
        w = np.load(weights) if isinstance(weights, str) else weights
        self.w_in, self.w_h, self.b_in, self.b_h, self.w1, self.b1, self.w2, self.b2 = (
            np.asarray(w[k], dtype=float) for k in ("w_in", "w_h", "b_in", "b_h", "w1", "b1", "w2", "b2"))
        self.reset()

    def reset(self):
        self.h = np.zeros(self.w_h.shape[1])       # its memory
        self.pictures = 0

    def see(self, x):
        """A new picture: update the memory. x: see features()"""
        a, b = np.split(self.w_in @ x + self.b_in, 3), np.split(self.w_h @ self.h + self.b_h, 3)
        reset, keep = sigmoid(a[0] + b[0]), sigmoid(a[1] + b[1])
        self.h = (1.0 - keep) * np.tanh(a[2] + reset * b[2]) + keep * self.h
        self.pictures += 1

    def __call__(self, ahead: float) -> np.ndarray:
        """Correction (x, y in m) to add to the place the Kalman filter expects `ahead` s after the last picture."""
        if self.pictures < 3:
            return np.zeros(2)                     # has not seen enough yet
        x = np.append(self.h, np.clip(ahead, 0.0, AHEAD) / AHEAD)
        return LIMIT * np.tanh(self.w2 @ np.tanh(self.w1 @ x + self.b1) + self.b2)


class Score:
    """Is the network any good on the real arm? Compares where it and the Kalman filter alone expected the object
    0.2 s ago with where the camera shows it now. Only while the object moves: a slow one is easy for both."""

    AHEAD, SPEED = 0.2, 0.08                       # s, m/s

    def __init__(self):
        self.open = deque()                        # (time, place expected by the filter, by the network)
        self.last = None
        self.sum, self.n = np.zeros(2), 0

    def see(self, t: float, place, track):
        """A new picture shows the object at `place` at time `t`. track: MotionFilter, already updated with it"""
        if self.last is None or t - self.last[0] > 0.3:
            self.open.clear()
        else:
            t0, p0 = self.last
            while self.open and self.open[0][0] <= t:
                when, kalman, ai = self.open.popleft()
                real = p0 + (place - p0) * (when - t0) / (t - t0)
                self.sum += [np.linalg.norm(kalman - real), np.linalg.norm(ai - real)]
                self.n += 1
        self.last = (t, place)
        if track.net and track.sure and track.speed > self.SPEED:
            self.open.append((t + self.AHEAD, track.straight(t + self.AHEAD), track.at(t + self.AHEAD)))

    def summary(self) -> str:
        if self.n < 20:
            return ""
        kalman, ai = 1000 * self.sum / self.n
        return (f"Đoán trước 0,2 giây lúc vật chạy trên 8 cm/giây: mạng AI sai trung bình {ai:.0f} mm, chỉ Kalman sai "
                f"{kalman:.0f} mm ({self.n} lần đo)")


class Delay:
    """How old is the picture the arm acts on? The camera writes into every picture when it was taken
    (header.stamp), YOLO passes this time on, and the node compares it with the clock."""

    def __init__(self):
        self.seen, self.told = deque(maxlen=50000), deque(maxlen=50000)     # s: YOLO is done, the arm is told
        self.unusable = 0                          # pictures without a usable time stamp

    def summary(self, look_ahead: float) -> str:
        if self.unusable > len(self.seen):
            return "Độ trễ: camera không ghi timestamp dùng được, đang lấy tạm 100 ms"
        if len(self.told) < 20:
            return ""
        seen, told = 1000 * np.array(self.seen), 1000 * np.array(self.told)
        return (f"Độ trễ theo timestamp (lúc đang thấy vật): từ lúc chụp hình tới lúc YOLO xong {seen.mean():.0f} ms (lâu nhất "
                f"{seen.max():.0f} ms), tới lúc ra lệnh {told.mean():.0f} ms, nên đoán trước "
                f"{told.mean() + 1000 * look_ahead:.0f} ms")
