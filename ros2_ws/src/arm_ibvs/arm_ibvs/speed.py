"""How fast to go, decided from what the camera sees (numpy only, no ROS here).

FuzzySpeed    fuzzy logic: far from the object or object running away -> fast, near and still -> calm
MotionFilter  Kalman filter: where the object is on the table and how fast it moves, so that the arm
              aims at where the object will be instead of where the last picture showed it
Both together need far less than 1 ms per step, on any laptop.
"""
import math

import numpy as np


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
    from its place: it is still as long as it stays within `still_radius` (m) of its average place."""

    def __init__(self, accel: float = 0.8, noise: float = 0.003, max_jump: float = 0.08,
                 still_radius: float = 0.008):
        self.accel, self.noise, self.max_jump, self.still_radius = accel, noise, max_jump, still_radius
        self.reset()

    def reset(self):
        self.t = None
        self.pos, self.vel = np.zeros(2), np.zeros(2)
        self.cov = np.zeros((2, 2))                # shared by x and y
        self.rest_at(np.zeros(2), math.inf)

    def rest_at(self, place, t: float):
        """The object has a new place since time `t`: start averaging there."""
        self.rest, self.seen, self.rest_t = place, 1, t

    @property
    def speed(self) -> float:
        return float(np.linalg.norm(self.vel))

    def still_for(self, t: float) -> float:
        """Seconds the object has been lying at the same place at time `t`."""
        return max(t - self.rest_t, 0.0)

    def update(self, t: float, pos):
        """New measurement `pos` (x, y) from a picture taken at time `t`."""
        pos = np.asarray(pos, dtype=float)
        if self.t is not None and t <= self.t:
            return                                 # older than the last one
        dt = None if self.t is None else t - self.t
        if dt is None or dt > 1.0 or np.linalg.norm(pos - self.at(t)) > self.max_jump:
            self.t, self.pos, self.vel = t, pos, np.zeros(2)      # first sight, or another object
            self.cov = np.diag([self.noise ** 2, 0.05 ** 2])
            self.rest_at(pos, t)
            return
        a = np.array([[1.0, dt], [0.0, 1.0]])
        q = self.accel ** 2 * np.array([[dt ** 4 / 4, dt ** 3 / 2], [dt ** 3 / 2, dt ** 2]])
        cov = a @ self.cov @ a.T + q
        gain = cov[:, 0] / (cov[0, 0] + self.noise ** 2)
        error = pos - (self.pos + self.vel * dt)
        self.t, self.pos, self.vel = t, self.pos + self.vel * dt + gain[0] * error, self.vel + gain[1] * error
        self.cov = cov - np.outer(gain, cov[0])
        self.seen = min(self.seen + 1, 18)         # average over about the last second
        self.rest = self.rest + (pos - self.rest) / self.seen
        if np.linalg.norm(self.pos - self.rest) > self.still_radius:
            self.rest_at(self.pos, t)

    def at(self, t: float, moving: float = 1.0) -> np.ndarray:
        """Expected position (x, y) at time `t`. `moving` 0..1: how much of its velocity to believe.
        A lost object is not followed further than 0.6 s."""
        return self.pos + self.vel * moving * float(np.clip(t - self.t, 0.0, 0.6))
