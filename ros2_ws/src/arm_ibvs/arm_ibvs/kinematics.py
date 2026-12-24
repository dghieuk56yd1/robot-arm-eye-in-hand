"""Minimal serial-chain kinematics from a URDF string (numpy only, no ROS deps)."""
import xml.etree.ElementTree as ET
from dataclasses import dataclass
from typing import Dict, List, Optional

import numpy as np


def rpy_to_matrix(r: float, p: float, y: float) -> np.ndarray:
    cr, sr, cp, sp, cy, sy = np.cos(r), np.sin(r), np.cos(p), np.sin(p), np.cos(y), np.sin(y)
    return np.array([
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ])


def axis_angle(axis: np.ndarray, angle: float) -> np.ndarray:
    a = axis / np.linalg.norm(axis)
    k = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
    return np.eye(3) + np.sin(angle) * k + (1 - np.cos(angle)) * k @ k


def rot_log(r: np.ndarray) -> np.ndarray:
    """Rotation matrix -> rotation vector."""
    c = np.clip((np.trace(r) - 1) / 2, -1.0, 1.0)
    th = np.arccos(c)
    if th < 1e-9:
        return np.zeros(3)
    w = np.array([r[2, 1] - r[1, 2], r[0, 2] - r[2, 0], r[1, 0] - r[0, 1]])
    return w * th / (2 * np.sin(th))


@dataclass
class _Joint:
    name: str
    jtype: str
    origin: np.ndarray       # 4x4
    axis: np.ndarray


class Chain:
    """Chain from `base` to `tip`; joint values are given by name, missing joints = 0."""

    def __init__(self, urdf_xml: str, base: str, tip: str):
        root = ET.fromstring(urdf_xml)
        by_child: Dict[str, ET.Element] = {}
        for j in root.findall("joint"):
            by_child[j.find("child").get("link")] = j

        joints: List[_Joint] = []
        link = tip
        while link != base:
            if link not in by_child:
                raise ValueError(f"no path from {base} to {tip} (stuck at {link})")
            j = by_child[link]
            o = j.find("origin")
            xyz = [float(v) for v in (o.get("xyz", "0 0 0") if o is not None else "0 0 0").split()]
            rpy = [float(v) for v in (o.get("rpy", "0 0 0") if o is not None else "0 0 0").split()]
            t = np.eye(4)
            t[:3, :3] = rpy_to_matrix(*rpy)
            t[:3, 3] = xyz
            ax = j.find("axis")
            axis = np.array([float(v) for v in (ax.get("xyz") if ax is not None else "1 0 0").split()])
            joints.append(_Joint(j.get("name"), j.get("type"), t, axis))
            link = j.find("parent").get("link")
        self.joints = list(reversed(joints))
        self.movable = [j.name for j in self.joints if j.jtype in ("revolute", "continuous", "prismatic")]

    def fk(self, q: Dict[str, float]) -> np.ndarray:
        t = np.eye(4)
        for j in self.joints:
            t = t @ j.origin
            if j.jtype in ("revolute", "continuous"):
                m = np.eye(4)
                m[:3, :3] = axis_angle(j.axis, q.get(j.name, 0.0))
                t = t @ m
            elif j.jtype == "prismatic":
                m = np.eye(4)
                m[:3, 3] = j.axis * q.get(j.name, 0.0)
                t = t @ m
        return t

    def jacobian(self, q: Dict[str, float], names: List[str], frame: str = "tip",
                 eps: float = 1e-6) -> np.ndarray:
        """6xN geometric Jacobian [v; w] of the tip, expressed in `frame` ('tip' or 'base')."""
        t0 = self.fk(q)
        jac = np.zeros((6, len(names)))
        for i, n in enumerate(names):
            qq = dict(q)
            qq[n] = qq.get(n, 0.0) + eps
            t1 = self.fk(qq)
            jac[:3, i] = (t1[:3, 3] - t0[:3, 3]) / eps
            jac[3:, i] = rot_log(t1[:3, :3] @ t0[:3, :3].T) / eps
        if frame == "tip":
            r_t = t0[:3, :3].T
            jac[:3] = r_t @ jac[:3]
            jac[3:] = r_t @ jac[3:]
        return jac


def dls_pinv(a: np.ndarray, damping: float = 0.02) -> np.ndarray:
    """Damped least-squares pseudo-inverse (robust near singularities)."""
    m = a.shape[0]
    return a.T @ np.linalg.inv(a @ a.T + damping ** 2 * np.eye(m))


def project(point_cam: np.ndarray) -> Optional[np.ndarray]:
    """Point in optical frame (z forward) -> normalized image coords (x, y)."""
    if point_cam[2] <= 1e-6:
        return None
    return point_cam[:2] / point_cam[2]
