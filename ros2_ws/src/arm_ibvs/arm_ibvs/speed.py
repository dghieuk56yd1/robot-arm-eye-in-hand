"""How fast to go, decided from what the camera sees (numpy only, no ROS here).

FuzzySpeed    fuzzy logic: far from the object or object running away -> fast, near and still -> calm
MotionFilter  Kalman filter: where the object is on the table and how fast it moves, so that the arm
              aims at where the object will be instead of where the last picture showed it
ServoModel    where the servos really are while they run after the commanded joints
All together need far less than 1 ms per step, on any laptop.
"""
import math

import numpy as np

from arm_ibvs.predictor import features


def degrees_of(x: float, borders) -> np.ndarray:
    """How much `x` is "low", "middle" and "high", each 0..1 with sum 1 (borders = low, middle, high)."""
    low, mid, high = borders
    up = np.clip((x - low) / (mid - low), 0.0, 1.0)
    top = np.clip((x - mid) / (high - mid), 0.0, 1.0)
    return np.array([1.0 - up, up - top, top])


class FuzzySpeed:
    """Nine rules "IF distance is ... AND the object is ... THEN gain = ..." blended smoothly.

    rules: gains (1/s), rows = near, middle, far; columns = object still, moving, moving fast."""

    def __init__(self, near_far, still_fast, rules):
        self.near_far, self.still_fast = list(near_far), list(still_fast)
        self.rules = np.asarray(rules, dtype=float).reshape(3, 3)

    def __call__(self, distance: float, speed: float) -> float:
        """Gain for a distance (m) and an object speed (m/s)."""
        return float(degrees_of(distance, self.near_far) @ self.rules @ degrees_of(speed, self.still_fast))

    def moving(self, speed: float) -> float:
        """How much the object counts as moving: 0 = lies still ... 1."""
        return float(1.0 - degrees_of(speed, self.still_fast)[0])


class MotionFilter:
    """Position and velocity of the object on the table (base frame, m and m/s); between two pictures
    the velocity is taken as constant, `accel` (m/s^2) says how suddenly a hand may change it.
    Whether the object lies still is not read from the velocity (a trembling box looks like motion) but
    from its place: it is still as long as it stays within `still_radius` (m) of its average place.
    `net`: neural network (predictor.py) that corrects the expected place, None = Kalman filter alone."""

    def __init__(self, accel: float = 0.8, noise: float = 0.003, max_jump: float = 0.08,
                 still_radius: float = 0.008, net=None):
        self.accel, self.noise, self.max_jump, self.still_radius = accel, noise, max_jump, still_radius
        self.net = net
        self.reset()

    def reset(self):
        self.t = None
        self.count, self.first_t = 0, 0.0          # pictures that showed it at about this place, since when
        self.pos, self.vel = np.zeros(2), np.zeros(2)
        self.cov = np.zeros((2, 2))                # shared by x and y
        self.other = None                          # somewhere else: place, pictures, first and last time
        self.seen_at = np.zeros(2)                 # measured place in the last picture
        self.jitter = 0.002                        # m: how far the pictures lie beside the expected place
        if self.net:
            self.net.reset()
        self.rest_at(np.zeros(2), math.inf)

    def rest_at(self, place, t: float):
        """The object has a new place since time `t`: start averaging there."""
        self.rest, self.seen, self.rest_t = place, 1, t

    @property
    def speed(self) -> float:
        return float(np.linalg.norm(self.vel))

    @property
    def sure(self) -> bool:
        """Seen several times at the same place, not just a wrong detection in one or two pictures."""
        return self.count >= 3 and self.t - self.first_t > 0.3

    def still_for(self, t: float) -> float:
        """Seconds the object has been lying at the same place at time `t`."""
        return max(t - self.rest_t, 0.0)

    def update(self, t: float, pos) -> bool:
        """New measurement `pos` (x, y) from a picture taken at time `t`. False: not believed, it lies
        somewhere else and was not yet seen there 3 times in a row (a wrong detection made the arm jump)."""
        pos = np.asarray(pos, dtype=float)
        if self.t is not None and t <= self.t:
            return False                           # older than the last one
        dt = None if self.t is None else t - self.t
        first, seen = t, 0
        if self.sure and dt <= 1.0 and np.linalg.norm(pos - self.straight(t)) > self.max_jump:
            old = self.other
            if old and t - old[3] < 0.5 and np.linalg.norm(pos - old[0]) < self.max_jump:
                first, seen = old[2], old[1]
            self.other = (pos, seen + 1, first, t)
            if seen < 2:
                return False
        self.other = None
        if dt is None or np.linalg.norm(pos - self.pos) > self.max_jump or (dt > 0.5 and not self.sure):
            self.count, self.first_t = seen, first     # something new
        self.count += 1
        if dt is None or dt > 1.0 or np.linalg.norm(pos - self.straight(t)) > self.max_jump:
            self.t, self.pos, self.vel = t, pos, np.zeros(2)      # another object, or seen again after a while
            self.cov = np.diag([self.noise ** 2, 0.05 ** 2])
            self.seen_at, self.input = pos, None
            if self.net:
                self.net.reset()
            self.rest_at(pos, t)
            return True
        a = np.array([[1.0, dt], [0.0, 1.0]])
        q = self.accel ** 2 * np.array([[dt ** 4 / 4, dt ** 3 / 2], [dt ** 3 / 2, dt ** 2]])
        cov = a @ self.cov @ a.T + q
        gain = cov[:, 0] / (cov[0, 0] + self.noise ** 2)
        error = pos - (self.pos + self.vel * dt)
        self.jitter += 0.15 * (min(float(np.linalg.norm(error)), 0.03) - self.jitter)
        self.t, self.pos, self.vel = t, self.pos + self.vel * dt + gain[0] * error, self.vel + gain[1] * error
        self.cov = cov - np.outer(gain, cov[0])
        self.input = features(pos - self.seen_at, dt, error, self.vel)
        self.seen_at = pos
        if self.net:
            self.net.see(self.input)
        self.seen = min(self.seen + 1, 18)         # average over about the last second
        self.rest = self.rest + (pos - self.rest) / self.seen
        if np.linalg.norm(self.pos - self.rest) > self.still_radius:
            self.rest_at(self.pos, t)
        return True

    def straight(self, t: float, moving: float = 1.0) -> np.ndarray:
        """Position (x, y) at time `t` if the object goes straight on (Kalman filter alone)."""
        return self.pos + self.vel * moving * float(np.clip(t - self.t, 0.0, 0.6))

    def at(self, t: float, moving: float = 1.0) -> np.ndarray:
        """Expected position (x, y) at time `t`. `moving` 0..1: how much of its velocity to believe.
        A lost object is not followed further than 0.6 s."""
        place = self.straight(t, moving)
        return place + moving * self.net(t - self.t) if self.net else place

    def velocity(self, t: float, moving: float = 1.0) -> np.ndarray:
        """Expected velocity (x, y) at time `t`."""
        if not self.net:
            return self.vel * moving
        return self.vel * moving + moving * (self.net(t - self.t + 0.05) - self.net(t - self.t - 0.05)) / 0.1


class ServoModel:
    """Copy of the motion law in the ESP32 (motion.h). The servos follow the commanded joints with limited
    speed and acceleration, at 40 deg/s the base is 0.2 s behind. With the command taken for the real pose,
    the camera's own movement looked like a running object and the base swung to and fro after it."""

    STEP = 0.01                                    # s, as in the ESP32

    def __init__(self, max_speed, max_accel):
        self.max_speed, self.max_accel = np.radians(max_speed), np.radians(max_accel)   # per joint
        self.t = None

    def update(self, t: float, command) -> np.ndarray:
        """Joint positions (rad) at time `t`. `command`: where the ESP32 is told to go from now on."""
        if self.t is None or not 0.0 <= t - self.t < 0.5:
            self.t, self.pos, self.vel = t, np.array(command, dtype=float), np.zeros(len(command))
        for _ in range(int((t - self.t) / self.STEP + 1e-6)):
            self.t += self.STEP
            left = self.goal - self.pos
            wish = np.sign(left) * np.minimum(np.sqrt(2.0 * self.max_accel * np.abs(left)), self.max_speed)
            dv = self.max_accel * self.STEP
            vel = np.clip(wish, self.vel - dv, self.vel + dv)
            there = (vel * left >= 0.0) & (np.abs(vel) * self.STEP >= np.abs(left))
            self.vel = np.where(there, left / self.STEP, vel)
            self.pos = np.where(there, self.goal, self.pos + vel * self.STEP)
        self.goal = np.array(command, dtype=float)
        return self.pos
