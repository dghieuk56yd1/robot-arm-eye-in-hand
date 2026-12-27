"""Neural network that chooses the gain of the control law, 30 times a second (numpy only, no ROS here).

The arm goes towards the object with  speed = gain x distance  (+ the speed of the object itself). A high gain is
quick but hands every trembling of the picture on to the servos; a low gain is calm but slow. The network looks at the
situation and decides. It was first taught to copy the fuzzy rules in speed.py and then got better by itself: it
tried small changes in a simulation of this arm and kept what stayed close to the object with fewer jerks
(reinforcement learning, tools/train_gain.py, which writes config/gain.npz).
Whatever it says stays between LOW and HIGH, and the speed limits of the arm apply after it."""
from collections import deque

import numpy as np

LOW, HIGH = 0.3, 6.0            # gain (1/s)
START = 1.0                     # gain before the first step


def inputs(distance, speed, away, closing, age, jitter, base, last) -> np.ndarray:
    """What the network is told, one number per step or arrays for many arms at once.
    distance: object to aim (m)                       speed: of the object (m/s)
    away: how fast the object runs from the aim (m/s, negative = it comes closer)
    closing: how fast the arm already goes towards it (m/s)
    age: of the last picture (s)                      jitter: how far the pictures lie beside the expected place (m)
    base: speed of the base servo, 1 = its limit      last: gain of the last step (1/s)"""
    x = (np.log((distance + 0.002) / 0.03), speed / 0.1 - 1.0, away / 0.1, closing / 0.1, (age - 0.1) / 0.05,
         np.log(jitter / 0.002), 2.0 * base - 1.0, np.log(last / 2.0))
    return np.clip(np.stack(x, axis=-1), -4.0, 4.0)


def to_gain(out):
    """Output of the last neuron -> gain"""
    return LOW * (HIGH / LOW) ** (1.0 / (1.0 + np.exp(-out)))


class GainNet:
    def __init__(self, weights):
        """weights: path of the .npz file, or a dict with the same arrays"""
        w = np.load(weights) if isinstance(weights, str) else weights
        self.w1, self.b1, self.w2, self.b2 = (np.asarray(w[k], dtype=float) for k in ("w1", "b1", "w2", "b2"))
        self.reset()

    def reset(self):
        self.last = START

    def __call__(self, distance, speed, away, closing, age, jitter, base) -> float:
        x = inputs(distance, speed, away, closing, age, jitter, base, self.last)
        self.last = float(to_gain(np.tanh(x @ self.w1 + self.b1) @ self.w2 + self.b2))
        return self.last


class GainLog:
    """To compare on the real arm, with and without AI=0: which gains were chosen, how close did the arm stay?"""

    def __init__(self):
        self.rows = deque(maxlen=50000)

    def see(self, gain: float, distance: float, speed: float):
        self.rows.append((gain, distance, speed))

    def summary(self, who: str) -> str:
        if len(self.rows) < 90:                     # 3 s
            return ""
        gain, distance, speed = np.array(self.rows).T
        low, high = np.percentile(gain, [5, 95])
        text = f"Hệ số điều khiển do {who} chọn: từ {low:.1f} tới {high:.1f}, trung bình {gain.mean():.1f}"
        moving = speed > 0.04
        if moving.sum() > 90:
            text += f"; lúc vật chạy trên 4 cm/giây, tay cách vật trung bình {100 * distance[moving].mean():.1f} cm"
        return text.replace(".", ",")
