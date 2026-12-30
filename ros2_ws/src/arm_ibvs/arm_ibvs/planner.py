"""Short joint paths near the object: straight tool lines and twisted grasps (no ROS here).

The arm has 5 joints: with the fingers pointing at the table, wrist roll (joint4) can turn the
jaws by about +-25 deg to follow a bottle lying at an angle, at the price of tilting the hand.
"""
from typing import Dict, List, Optional, Sequence, Tuple

import numpy as np

from arm_ibvs.kinematics import Chain

Limits = Dict[str, Tuple[float, float]]


def _clamp(q: Dict[str, float], names: Sequence[str], limits: Limits, margin: float):
    for n in names:
        if n in limits:
            q[n] = min(max(q[n], limits[n][0] + margin), limits[n][1] - margin)


def plan_line(chain: Chain, q0: Dict[str, float], joints: Sequence[str], direction, dist: float,
              limits: Limits, min_z: Optional[float] = None, step: float = 0.004,
              margin: float = 0.04) -> Tuple[List[Dict[str, float]], float]:
    """Joint path that moves the tool straight along `direction` (base frame) while the hand keeps
    its pitch. Returns (path, distance covered); stops early at height `min_z` or where the
    line leaves the reach of the arm. If a constant pitch does not get there, the pitch may drift."""
    best = _line(chain, q0, joints, direction, dist, limits, min_z, step, margin, 0.1)
    if best[1] < best[2] - 0.004:
        loose = _line(chain, q0, joints, direction, dist, limits, min_z, step, margin, 0.01)
        if loose[1] > best[1]:
            best = loose
    return best[0], best[1]


def _line(chain, q0, joints, direction, dist, limits, min_z, step, margin, hold):
    d = np.asarray(direction, dtype=float)
    d = d / np.linalg.norm(d)
    t0 = chain.fk(q0)
    p0, z0 = t0[:3, 3], t0[:3, 2]
    if min_z is not None and d[2] < 0:
        dist = min(dist, max(0.0, (p0[2] - min_z) / -d[2]))
    q, path, done = dict(q0), [dict(q0)], 0.0
    n = max(1, int(np.ceil(dist / step)))
    pitch = list(joints).index("joint2")
    for i in range(1, n + 1):
        goal, trial = p0 + d * dist * i / n, dict(q)
        for _ in range(8):
            t = chain.fk(trial)
            e = goal - t[:3, 3]
            jac = chain.jacobian(trial, list(joints), frame="base")
            axis = jac[3:, pitch] / np.linalg.norm(jac[3:, pitch])
            a = np.vstack([jac[:3], hold * (axis @ jac[3:])])
            b = np.append(e, hold * (axis @ np.cross(t[:3, 2], z0)))
            free = np.ones(len(joints), dtype=bool)
            for _ in range(3):                               # joints stuck at a limit: others take over
                af = a * free
                dq = af.T @ np.linalg.solve(af @ af.T + 1e-6 * np.eye(4), b)
                stuck = [n in limits and ((trial[n] >= limits[n][1] - margin - 1e-9 and v > 0)
                                          or (trial[n] <= limits[n][0] + margin + 1e-9 and v < 0))
                         for n, v in zip(joints, dq)]
                if not np.any(free & stuck):
                    break
                free &= ~np.array(stuck)
            for name, v in zip(joints, np.clip(dq, -0.1, 0.1)):
                trial[name] += float(v)
            _clamp(trial, joints, limits, margin)
        if np.linalg.norm(chain.fk(trial)[:3, 3] - goal) > 0.006:
            break
        q = trial
        path.append(dict(q))
        done = dist * i / n
    return path, done, dist


def jaw_yaw(t: np.ndarray) -> float:
    """Direction (rad, base frame) of an object lying square between the fingers of tool pose `t`:
    perpendicular to the closing direction (tool y), seen from above; modulo pi."""
    return float(np.arctan2(-t[0, 1], t[1, 1]))


def wrap_half(a: float) -> float:
    """Angle modulo pi, in (-pi/2, pi/2]: a bottle axis has no front."""
    return float((a + np.pi / 2) % np.pi - np.pi / 2)


def plan_twist(chain: Chain, q_end: Dict[str, float], axis_angle: float, limits: Limits,
               max_tilt: float = 0.5, max_yaw: float = 0.6) -> Optional[Dict[str, float]]:
    """Grasp pose with the finger tips where `q_end` has them, but turned with joint4 so that the
    jaws close across an object whose long axis points along `axis_angle` (rad, base frame).
    None if turning would not help."""
    tip = chain.fk(q_end)[:3, 3]
    want = wrap_half(axis_angle - jaw_yaw(chain.fk(q_end)))
    if abs(want) < np.radians(6):
        return None
    want = float(np.clip(want, -max_yaw, max_yaw))
    target = jaw_yaw(chain.fk(q_end)) + want
    best = None
    side = None
    for phi in np.radians([10, 16, 22, 28, 34, 40]):
        for sgn in ((1, -1) if side is None else (side,)):
            for pitch in np.arange(2.0, 3.2, 0.12):          # joint2 + joint3 + joint5
                q = dict(q_end)
                q["joint4"] = float(sgn * phi)
                for _ in range(12):
                    q["joint5"] = pitch - q["joint2"] - q["joint3"]
                    _clamp(q, ["joint5"], limits, 0.05)
                    e = tip - chain.fk(q)[:3, 3]
                    if np.linalg.norm(e) < 1e-3:
                        break
                    jac = chain.jacobian(q, ["joint1", "joint2", "joint3"], frame="base")[:3]
                    dq = jac.T @ np.linalg.solve(jac @ jac.T + 1e-5 * np.eye(3), e)
                    for name, v in zip(("joint1", "joint2", "joint3"), np.clip(dq, -0.2, 0.2)):
                        q[name] += float(v)
                    _clamp(q, ["joint1", "joint2", "joint3"], limits, 0.05)
                t = chain.fk(q)
                if np.linalg.norm(tip - t[:3, 3]) > 0.003:
                    continue
                tilt = float(np.arccos(np.clip(-t[2, 2], -1, 1)))
                if tilt > max_tilt:
                    continue
                off = abs(wrap_half(target - jaw_yaw(t)))
                cost = off ** 2 + (0.35 * tilt) ** 2
                if best is None or cost < best[0]:
                    best = (cost, off, q)
        if side is None and best is not None:
            side = 1 if best[2]["joint4"] > 0 else -1
    if best is None or best[1] > abs(want) - np.radians(3):
        return None
    return best[2]


def time_path(path: List[Dict[str, float]], joints: Sequence[str], length: float, speed: float,
              max_vel: float, dt: float = 0.1, even: bool = True) -> List[Tuple[float, List[float], List[float]]]:
    """Smooth timing (starts and ends at rest) of an evenly spaced path:
    [(time, positions, velocities)]. `speed` = peak tool speed (m/s), `max_vel` = peak joint speed.
    Not `even`: slow only where the joints have to turn far (the last cm of a nearly straight arm), not all the way."""
    p = np.array([[q[j] for j in joints] for q in path])
    n = len(p) - 1
    if n < 1:
        return []
    if even:
        k = np.arange(n + 1) / n                             # fraction of the way at each point
        slope = np.gradient(p, axis=0) * n                   # d(joint) / d(fraction)
        dur = max(0.6, 1.5 * length / speed, 1.5 * float(np.abs(slope).max()) / max_vel)
    else:
        need = np.maximum(length / n / speed, np.abs(np.diff(p, axis=0)).max(axis=1) / max_vel)     # s per piece
        k = np.append(0.0, np.cumsum(need) / need.sum())
        slope = np.gradient(p, k, axis=0)
        dur = max(0.6, 1.5 * float(need.sum()), 1.5 * float(np.abs(slope).max()) / max_vel)
    out = []
    steps = max(2, int(np.ceil(dur / dt)))
    for i in range(1, steps + 1):
        u = i / steps
        s, ds = 3 * u ** 2 - 2 * u ** 3, 6 * u * (1 - u) / dur
        pos = [float(np.interp(s, k, p[:, c])) for c in range(p.shape[1])]
        vel = [float(np.interp(s, k, slope[:, c]) * ds) for c in range(p.shape[1])]
        out.append((u * dur, pos, vel))
    return out
