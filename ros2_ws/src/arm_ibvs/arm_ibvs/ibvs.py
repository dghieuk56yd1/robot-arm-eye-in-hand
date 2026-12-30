"""Image-Based Visual Servoing for a point feature + depth (Chaumette & Hutchinson 2006).

Features  s = [x, y, Z]  (x, y normalized image coords, Z depth along optical axis)
Error     e = s - s*
Camera twist v_c = (v, w) in the optical frame:
  x_dot = L_x v_c,  with
  L_x = [[-1/Z,  0,   x/Z,  x*y,    -(1+x^2),  y],
         [ 0,  -1/Z,  y/Z,  1+y^2,  -x*y,     -x],
         [ 0,    0,   -1,   -y*Z,    x*Z,      0]]
Joint law (eye-in-hand, 5-DOF => least squares):
  q_dot = -(W L J_c)^+ W (lambda * e - L_v v_o)
lambda comes from the fuzzy rules in speed.py, v_o = speed of the object itself (0 when it lies still).
J_c = camera Jacobian expressed in the optical frame. W selects which features are servoed
(W_z = 0 while aligning, 1 while approaching).
"""
from typing import Optional, Sequence, Tuple

import numpy as np

from arm_ibvs.kinematics import dls_pinv


def interaction_matrix(x: float, y: float, z: float) -> np.ndarray:
    z = max(z, 1e-3)
    return np.array([
        [-1 / z, 0, x / z, x * y, -(1 + x * x), y],
        [0, -1 / z, y / z, 1 + y * y, -x * y, -x],
        [0, 0, -1, -y * z, x * z, 0],
    ])


def avoid_limits(solve, n: int, q: Optional[Sequence[float]] = None,
                 lower: Optional[Sequence[float]] = None, upper: Optional[Sequence[float]] = None,
                 margin: float = 0.08) -> np.ndarray:
    """Run `solve(mask)` (mask = usable joints, returns q_dot) and drop every joint that is within
    `margin` of a limit and would move further into it, so MoveIt Servo never halts the whole arm;
    the remaining joints take over the task."""
    mask = np.ones(n, dtype=bool)
    q_dot = solve(mask)
    if q is None or lower is None or upper is None:
        return q_dot
    q, lo, hi = (np.asarray(v, dtype=float) for v in (q, lower, upper))
    for _ in range(n):
        bad = mask & (((q > hi - margin) & (q_dot > 0)) | ((q < lo + margin) & (q_dot < 0)))
        if not bad.any():
            break
        mask &= ~bad
        q_dot = solve(mask)
    return q_dot


def ibvs_joint_velocity(
    s: np.ndarray, s_star: np.ndarray, j_cam: np.ndarray, gain: float,
    weights: Tuple[float, float, float] = (1.0, 1.0, 1.0), damping: float = 0.02,
    max_vel=0.5, q=None, lower=None, upper=None, margin: float = 0.08,
    v_obj=None, posture=None,
) -> Tuple[np.ndarray, np.ndarray]:
    """Return (q_dot, e). `j_cam` is 6xN in the optical frame. With q/lower/upper, joints at a
    limit are left out (see avoid_limits). `v_obj` (m/s, optical frame): the object's own speed.
    `posture` (rad/s): joint motion wanted besides, done only as far as it does not disturb the image.
    `max_vel` (rad/s): one number or one per joint."""
    e = s - s_star
    w = np.diag(weights)
    lx = interaction_matrix(*s)
    task = w @ lx @ j_cam                              # 3xN
    want = -gain * e if v_obj is None else lx[:, :3] @ np.asarray(v_obj, dtype=float) - gain * e

    def solve(mask):
        out = np.zeros(j_cam.shape[1])
        if mask.any():
            a = task[:, mask]
            pinv = dls_pinv(a, damping)
            out[mask] = pinv @ (w @ want)
            if posture is not None:
                rest = np.asarray(posture, dtype=float)[mask]
                out[mask] += rest - pinv @ (a @ rest)
        return out

    q_dot = avoid_limits(solve, j_cam.shape[1], q, lower, upper, margin)
    peak = np.max(np.abs(q_dot) / max_vel) if q_dot.size else 0.0
    if peak > 1.0:
        q_dot /= peak                                   # keep direction, limit speed
    return q_dot, e


def ground_axis(cam_t: np.ndarray, x: float, y: float, theta: float, height: float):
    """Direction (rad, base frame) on the table of an image line through the normalized point (x, y)
    at image angle `theta` (camera pose `cam_t` in the base frame); None if it is not on the table."""
    pts = []
    for s in (-0.05, 0.05):
        d = cam_t[:3, :3] @ np.array([x + s * np.cos(theta), y + s * np.sin(theta), 1.0])
        if d[2] > -1e-3:
            return None
        pts.append(cam_t[:3, 3] + d * (height - cam_t[2, 3]) / d[2])
    d = pts[1] - pts[0]
    return float(np.arctan2(d[1], d[0]))


def turn(a, b) -> np.ndarray:
    """The smallest rotation (3x3) that turns direction `a` into direction `b` (not opposite to it)."""
    a, b = np.asarray(a) / np.linalg.norm(a), np.asarray(b) / np.linalg.norm(b)
    k = np.cross(a, b)
    k = np.array([[0.0, -k[2], k[1]], [k[2], 0.0, -k[0]], [-k[1], k[0], 0.0]])
    return np.eye(3) + k + k @ k / (1.0 + a @ b)


def mean_axis(angles: Sequence[float]) -> Tuple[float, float]:
    """Mean of directions that are equal modulo pi, and their agreement 0..1."""
    z = np.mean(np.exp(2j * np.asarray(angles)))
    return float(np.angle(z) / 2), float(abs(z))


def parse_objects(rows: Sequence[str]) -> dict:
    """["bottle height=0.02 grip=57", ...] -> {"bottle": {"height": 0.02, "grip": 57.0}, ...}"""
    known = ("height", "size", "grip", "min_z", "back", "right", "place_j1")
    out = {}
    for row in rows:
        if "=" not in row:
            continue
        words = row.split()
        i = next(k for k, w in enumerate(words) if "=" in w)     # class names may have spaces
        vals = {}
        for w in words[i:]:
            key, _, val = w.partition("=")
            if key not in known:
                raise ValueError(f"objects: unknown setting '{key}' in '{row}' (use {', '.join(known)})")
            vals[key] = float(val)
        out[" ".join(words[:i])] = vals
    return out
