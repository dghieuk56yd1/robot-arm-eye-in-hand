import sys
from pathlib import Path

import numpy as np

from arm_ibvs.gain import HIGH, LOW, START, GainLog, GainNet
from arm_ibvs.predictor import Predictor
from arm_ibvs.speed import FuzzySpeed, MotionFilter

sys.path.insert(0, str(Path(__file__).resolve().parents[4] / "tools"))
import train_gain as tool  # noqa: E402

NET = str(tool.CONFIG / "gain.npz")


def settled(distance, speed=0.0, away=0.0, closing=0.0, age=0.12, jitter=0.002, base=0.0):
    """The gain the network comes to when the situation stays the same"""
    net = GainNet(NET)
    for _ in range(60):
        gain = net(distance, speed, away, closing, age, jitter, base)
    return gain


def test_gain_stays_between_its_limits():
    net, rng = GainNet(NET), np.random.default_rng(0)
    for _ in range(500):
        gain = net(rng.uniform(0, 1), *rng.uniform([0, -1, -1], 1), rng.uniform(0, 0.6), rng.uniform(1e-5, 0.03),
                   rng.uniform(0, 1.5))
        assert LOW <= gain <= HIGH
    net.reset()
    assert net.last == START


def test_calm_at_the_aim_and_faster_from_further_away():
    assert settled(0.001) < 1.0
    distances = [0.001, 0.003, 0.01, 0.02, 0.04, 0.08]
    speeds = [d * settled(d) for d in distances]
    assert all(b > a for a, b in zip(speeds, speeds[1:]))


def test_simulated_arms_have_the_filter_of_the_real_one():
    rng, n, t = np.random.default_rng(1), 4, np.zeros(4)
    many = tool.Filters(n)
    one = [MotionFilter(tool.SET["hand_accel"], net=Predictor(str(tool.CONFIG / "predictor.npz"))) for _ in range(n)]
    fuzzy = FuzzySpeed(tool.SET["near_far"], tool.SET["still_fast"], tool.SET["speed_rules"])
    for k in range(150):
        t = t + rng.uniform(0.035, 0.1, n) + 1.2 * (rng.random(n) < 0.01)
        new = rng.random(n) < 0.8
        p = np.stack([0.25 + 0.05 * np.sin(1.3 * t + np.arange(n)), 0.06 * np.cos(0.9 * t)])
        p += rng.normal(0, 0.001, (2, n))
        many.update(t, p, new)
        for i in np.flatnonzero(new):
            one[i].update(t[i], p[:, i])
        if k < 5:
            continue
        speed = np.hypot(*many.vel)
        moving = np.array([fuzzy.moving(v) for v in speed])
        place, vel = many.ahead(t + 0.1, moving)
        for i, o in enumerate(one):
            assert np.allclose(o.at(t[i] + 0.1, moving[i]), place[:, i], atol=1e-5)
            assert np.allclose(o.velocity(t[i] + 0.1, moving[i]), vel[:, i], atol=0.03)
            assert abs(o.jitter - many.jitter[i]) < 1e-6
    d, v = rng.uniform(0, 0.2, 20), rng.uniform(0, 0.3, 20)
    assert np.allclose([fuzzy(a, b) for a, b in zip(d, v)], tool.fuzzy(None, d, v))


def test_network_beats_the_fuzzy_rules():
    w = np.load(NET)
    flat = np.concatenate([w[k].ravel() for k in ("w1", "b1", "w2", "b2")])[None]
    kind, fuzzy, (net,) = tool.test((flat, range(3 * 10 ** 6, 3 * 10 ** 6 + 192)))
    assert tool.cost(net, fuzzy)[0] < 0.95 * tool.cost(fuzzy, fuzzy)[0]
    assert net["miss"].mean() < fuzzy["miss"].mean() and net["jerks"].mean() < fuzzy["jerks"].mean()


def test_many_networks_at_once_say_the_same_as_one():
    w = tool.split(np.random.default_rng(0).normal(0, 0.5, (1, tool.WEIGHTS)))
    net = GainNet({k: v[0] for k, v in w.items()})
    x = [0.03, 0.1, 0.05, -0.02, 0.1, 0.003, 0.4]
    many = tool.nets(np.concatenate([w[k].ravel() for k in ("w1", "b1", "w2", "b2")])[None])
    assert np.isclose(net(*x), many(tool.inputs(*(np.array([v]) for v in x), np.array([START])))[0])


def test_summary_tells_how_close_the_arm_stayed():
    log = GainLog()
    assert log.summary("mạng AI") == ""
    for _ in range(100):
        log.see(1.5, 0.02, 0.1)
    assert "mạng AI" in log.summary("mạng AI") and "2,0 cm" in log.summary("mạng AI")
