"""Objects in the air: how far away they are shows their size in the picture."""
from types import SimpleNamespace

import numpy as np
import pytest

from arm_ibvs.ibvs import turn
from arm_ibvs.planner import time_path

SIZE, FX, WIDE = 0.08, 764.2, 0.45             # m longest side, px, width as a part of it


def test_turn_brings_one_direction_to_the_other():
    a, b = np.array([0.11, -0.02, 1.0]), np.array([0.0, 0.25, 1.0])
    r = turn(a, b)
    assert np.allclose(r @ a / np.linalg.norm(a), b / np.linalg.norm(b))
    assert np.allclose(r @ r.T, np.eye(3)) and np.isclose(np.linalg.det(r), 1.0)
    assert np.allclose(turn(a, a), np.eye(3))


def test_reach_is_slow_only_where_a_joint_turns_far():
    way = [{"a": 0.02 * i + (0.0 if i < 26 else 0.06 * (i - 26) ** 2), "b": 0.01 * i} for i in range(29)]
    slow, quick = (time_path(way, ["a", "b"], 0.11, 0.1, 0.5, even=e) for e in (True, False))
    for path in slow, quick:
        t, pos, vel = (np.array([row[i] for row in path]) for i in range(3))
        assert np.allclose(pos[-1], [way[-1]["a"], way[-1]["b"]]) and np.allclose(vel[-1], 0.0)
        assert np.abs(vel).max() <= 0.5 + 1e-6 and np.abs(np.diff(pos, axis=0)).max() <= 0.5 * 0.1 * 1.05
    assert quick[-1][0] < 0.6 * slow[-1][0]


def picture(z, x=320.0, y=240.0):
    """Box YOLO sees of an upright bottle `z` m away, centre at (x, y) px, cut at the edge of the picture"""
    h = FX * SIZE / z
    x0, x1 = np.clip([x - WIDE * h / 2, x + WIDE * h / 2], 0, 640)
    y0, y1 = np.clip([y - h / 2, y + h / 2], 0, 480)
    return SimpleNamespace(center=SimpleNamespace(position=SimpleNamespace(x=(x0 + x1) / 2, y=(y0 + y1) / 2)),
                           size_x=x1 - x0, size_y=y1 - y0)


def watch(way):
    """What in_hand() says at the end, the camera (at the origin, looking along z) sees the bottle at the places `way`"""
    node_type = pytest.importorskip("arm_ibvs.ibvs_node").IbvsNode
    n = SimpleNamespace(fx=FX, width=640, height_px=480, held=None, held_at=None, sides=np.ones(2), target_t=0.0,
                        now=lambda: 0.0, obj=lambda *_: SIZE)
    for z in way:
        out = node_type.in_hand(n, picture(z), np.eye(4))
        n.held_at = np.array([0.0, 0.0, out[2]])
    return out


def test_distance_comes_from_the_size():
    assert watch([0.3] * 5)[2] == pytest.approx(0.3, rel=0.01)


def test_distance_stays_right_when_it_no_longer_fits_into_the_picture():
    assert watch([0.3] * 30 + list(np.linspace(0.3, 0.1, 60)) + [0.1] * 20)[2] == pytest.approx(0.1, rel=0.05)


def test_never_seen_whole_it_is_at_least_not_taken_for_far():
    assert watch([0.1] * 5)[2] < 0.14
