"""tools/test_base.py must find out how fast the base really turns."""
import sys
from pathlib import Path

import numpy as np
import pytest

pytest.importorskip("cv2")
pytest.importorskip("serial")
sys.path.insert(0, str(Path(__file__).resolve().parents[4] / "tools"))
from test_base import CLOCK, ESP32, STEP, WAYS, fit, settings, verdict  # noqa: E402

PX = 3.4                                           # px the picture moves per deg


def follow(goal, speed, accel):
    """deg of a servo with these limits that runs after `goal`"""
    at = v = 0.0
    out = []
    for g in goal:
        want = np.sign(g - at) * min(np.sqrt(2 * accel * abs(g - at)), speed)
        v += np.clip(want - v, -accel * STEP, accel * STEP)
        at += v * STEP
        out.append(at)
    return np.array(out)


@pytest.mark.parametrize("speed, accel", [(18, 40), (22, 30), (45, 90)])
def test_finds_the_speed_of_the_base(speed, accel):
    turns = []
    for way in sorted(set(WAYS)):
        told = follow(np.full(len(CLOCK), float(way)), *ESP32)
        turns.append((0.0, told, PX * follow(told, speed, accel)))
    found, found_accel, error, px = fit(turns)
    assert abs(found - speed) <= 3 and 0.6 * accel <= found_accel <= 1.5 * accel
    assert error < 1.0 and abs(px / PX - 1) < 0.05


def test_verdict_names_the_cause():
    assert "Đế khỏe" in verdict(43, 43, 0.5, 1.6)[0]
    assert "SỤT ÁP" in verdict(43, 25, 0.5, 1.6)[0]
    assert "ESP32" in verdict(22, 22, 0.5, 3.0)[0]
    assert any("ĐẾ YẾU" in line for line in verdict(22, 22, 0.5, 1.6))
    assert any("KẸT" in line for line in verdict(22, 22, 5.0, 1.6))


def test_never_writes_an_impossible_speed():
    assert settings(45, 90, 45) == [45, 90]
    assert settings(40, 80, 30) == [30, 60]
    assert settings(27, 25, 5.4) == [16, 25]           # the supply broke down while the other servos ran
