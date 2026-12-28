import os
from types import SimpleNamespace

import numpy as np
import pytest

from arm_ibvs.predictor import LIMIT, Delay, Predictor, Score, features
from arm_ibvs.speed import MotionFilter

NET = os.path.join(os.path.dirname(__file__), "..", "config", "predictor.npz")


def reach(t):
    """A hand puts the object 16 cm further, from 1 s to 2 s, and stops."""
    u = np.clip(t - 1.0, 0.0, 1.0)
    return np.array([0.25, 0.16 * (10 * u ** 3 - 15 * u ** 4 + 6 * u ** 5)])


def miss(net, seed):
    """Mean error (m) of the place expected 0.2 s after each picture while the hand slows down and stops"""
    rng, k, out = np.random.default_rng(seed), MotionFilter(0.4, net=net), []
    for t in np.arange(0.0, 3.0, 1 / 18.5):
        k.update(t, reach(t) + rng.normal(0, 0.001, 2))
        if 1.4 < t < 2.2:
            out.append(np.linalg.norm(k.at(t + 0.2) - reach(t + 0.2)))
    return np.mean(out)


def test_network_knows_that_a_hand_stops():
    net = Predictor(NET)
    kalman, ai = (np.mean([miss(n, s) for s in range(5)]) for n in (None, net))
    assert ai < 0.8 * kalman


def test_untrained_network_changes_nothing():
    zero = {k: np.zeros_like(v) for k, v in np.load(NET).items()}
    a, b = MotionFilter(0.4), MotionFilter(0.4, net=Predictor(zero))
    for t in np.arange(0.0, 2.0, 0.05):
        a.update(t, reach(t))
        b.update(t, reach(t))
        assert np.allclose(a.at(t + 0.2), b.at(t + 0.2)) and np.allclose(a.velocity(t), b.velocity(t))


def test_correction_stays_small_whatever_happens():
    net, rng = Predictor(NET), np.random.default_rng(0)
    for _ in range(300):
        net.see(features(rng.normal(0, 1, 2), rng.uniform(0, 5), rng.normal(0, 1, 2), rng.normal(0, 5, 2)))
        for ahead in (-1.0, 0.0, 0.2, 9.0):
            assert np.abs(net(ahead)).max() <= LIMIT and np.isfinite(net(ahead)).all()


def test_object_that_lies_still_is_not_moved_by_the_network():
    k, rng = MotionFilter(0.4, net=Predictor(NET)), np.random.default_rng(3)
    for t in np.arange(0.0, 6.0, 1 / 18.5):
        k.update(t, [0.25, 0.0] + rng.normal(0, 0.001, 2))
        if t > 1.0:                                # moving = 0: the speed from the filter is far below still_fast
            assert k.speed < 0.035 and np.allclose(k.at(t + 0.2, 0.0), k.pos)
            assert np.linalg.norm(k.at(t + 0.2) - [0.25, 0.0]) < 0.008


def test_network_looks_ahead_before_grasping_too():
    pytest.importorskip("rclpy")
    from arm_ibvs.ibvs_node import IbvsNode

    def weight(waited, follow=False, net=Predictor(NET)):
        node = SimpleNamespace(follow=follow, track=SimpleNamespace(net=net), moving=lambda: 0.3, state_t=5.0, now=lambda: 5.0 + waited)
        return IbvsNode.foresight(node)

    assert weight(0.0) == weight(6.0) == 1.0       # keys 1 and 2: from the first moment on
    assert weight(7.0) == 0.5 and weight(8.0) == weight(60.0) == 0.0    # a base that swings gets its rest
    assert weight(0.0, follow=True) == weight(60.0, follow=True) == 0.3    # key 5: as fast as the object moves
    assert weight(0.0, net=None) == 0.3            # AI=0


def test_score_measures_both():
    rng, k, score = np.random.default_rng(1), MotionFilter(0.4, net=Predictor(NET)), Score()
    for t in np.arange(0.0, 20.0, 1 / 18.5):
        place = np.array([0.25, 0.08 * np.sin(2.5 * t)]) + rng.normal(0, 0.001, 2)
        if k.update(t, place):
            score.see(t, place, k)
    kalman, ai = 1000 * score.sum / score.n
    assert score.n > 150 and ai < kalman and "mạng AI sai" in score.summary()
    assert Score().summary() == ""


def test_delay_from_time_stamps():
    d = Delay()
    assert d.summary(0.06) == ""                   # nothing measured yet
    d.seen.extend([0.08, 0.12] * 20)
    d.told.extend([0.10, 0.14] * 20)
    text = d.summary(0.06)
    assert "YOLO xong 100 ms (lâu nhất 120 ms)" in text and "ra lệnh 120 ms" in text and "đoán trước 180 ms" in text
    d.unusable = 100
    assert "không ghi timestamp" in d.summary(0.06)
