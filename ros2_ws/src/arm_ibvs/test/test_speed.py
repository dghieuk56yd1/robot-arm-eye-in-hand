import numpy as np

from arm_ibvs.speed import FuzzySpeed, MotionFilter, degrees_of

RULES = [0.6, 1.5, 3.0, 1.2, 2.5, 3.5, 2.5, 3.5, 3.5]


def fuzzy():
    return FuzzySpeed([0.01, 0.035, 0.08], [0.02, 0.06, 0.15], RULES)


def test_degrees_always_sum_to_one():
    for x in np.linspace(-0.1, 0.3, 50):
        d = degrees_of(x, [0.01, 0.035, 0.08])
        assert abs(d.sum() - 1) < 1e-9 and (d >= 0).all()


def test_far_is_faster_than_near():
    f = fuzzy()
    gains = [f(d, 0.0) for d in np.linspace(0, 0.12, 40)]
    assert abs(gains[0] - 0.6) < 1e-9 and abs(gains[-1] - 2.5) < 1e-9
    assert all(b >= a - 1e-9 for a, b in zip(gains, gains[1:]))


def test_running_object_is_followed_faster():
    f = fuzzy()
    assert f(0.0, 0.2) > f(0.0, 0.05) > f(0.0, 0.0)
    assert f.moving(0.0) == 0.0 and f.moving(0.2) == 1.0


def test_filter_finds_speed_and_looks_ahead():
    rng, k = np.random.default_rng(0), MotionFilter()
    for i in range(60):                            # 18 pictures/s, 12 cm/s to the left, 2 mm noise
        t = i / 18
        k.update(t, [0.25, 0.12 * t] + rng.normal(0, 0.002, 2))
    assert np.allclose(k.vel, [0.0, 0.12], atol=0.03)
    assert np.allclose(k.at(t + 0.2), [0.25, 0.12 * (t + 0.2)], atol=0.01)


def test_still_object_counts_as_still():
    rng, k = np.random.default_rng(1), MotionFilter()
    speeds = []
    for i in range(200):
        k.update(i / 18, [0.25, 0.0] + rng.normal(0, 0.0005, 2))
        speeds.append(k.speed)
    assert max(speeds[20:]) < 0.02


def test_trembling_box_is_still_but_a_slow_hand_is_not():
    rng, k, hand = np.random.default_rng(2), MotionFilter(), MotionFilter()
    assert k.still_for(1e9) == 0.0                 # nothing seen yet
    longest = 0.0
    for i in range(180):                           # 10 s, 18 pictures/s
        t = i / 18
        k.update(t, [0.25, 0.0] + rng.normal(0, 0.0015, 2))       # 1.5 mm = 5-6 pixels
        hand.update(t, [0.25, 0.03 * t] + rng.normal(0, 0.0005, 2))
        longest = max(longest, hand.still_for(t))
    assert k.still_for(t) > 9.0 and longest < 1.0
    assert np.allclose(k.at(t + 0.2, 0.0), [0.25, 0.0], atol=0.005)


def test_other_object_restarts_the_filter():
    k = MotionFilter()
    for i in range(20):
        k.update(i / 18, [0.25, 0.1 * i / 18])
    k.update(20 / 18, [0.20, -0.10])
    assert np.allclose(k.pos, [0.20, -0.10]) and k.speed == 0.0 and k.still_for(20 / 18) == 0.0
