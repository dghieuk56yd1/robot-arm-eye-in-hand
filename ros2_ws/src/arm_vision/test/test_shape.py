import math

import cv2
import numpy as np

from arm_vision.shape import long_axis


def test_angle_of_a_lying_bottle():
    for deg in (-70, -25, 0, 25, 80):
        box = cv2.boxPoints(((320, 240), (200, 80), deg))
        box = np.concatenate([np.linspace(box[i], box[(i + 1) % 4], 10) for i in range(4)])
        a = math.degrees(long_axis(box))
        assert abs((a - deg + 90) % 180 - 90) < 1.0
        a = math.degrees(long_axis(box[::-1]))            # outline in the other direction
        assert abs((a - deg + 90) % 180 - 90) < 1.0


def test_round_object_has_no_axis():
    t = np.linspace(0, 2 * np.pi, 60, endpoint=False)
    assert math.isnan(long_axis(np.stack([320 + 60 * np.cos(t), 240 + 66 * np.sin(t)], 1)))
    assert math.isnan(long_axis([]))
