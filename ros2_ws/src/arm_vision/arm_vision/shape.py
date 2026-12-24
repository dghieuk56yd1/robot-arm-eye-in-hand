"""Long axis of an object from its segmentation outline."""
import math

import cv2
import numpy as np


def long_axis(outline, min_ratio: float = 1.35) -> float:
    """Image angle (rad, x right / y down, modulo pi) of the long axis of a closed outline (Nx2 px),
    nan if the shape is about as wide as long (ball, orange) or too small."""
    pts = np.asarray(outline, dtype=np.float32).reshape(-1, 1, 2)
    if len(pts) < 5:
        return math.nan
    m = cv2.moments(pts)
    if abs(m["m00"]) < 200:
        return math.nan
    sgn = 1.0 if m["m00"] > 0 else -1.0
    a, b, c = sgn * m["mu20"], sgn * m["mu11"], sgn * m["mu02"]
    root = math.hypot((a - c) / 2, b)
    big, small = (a + c) / 2 + root, (a + c) / 2 - root
    if small <= 0 or math.sqrt(big / small) < min_ratio:
        return math.nan
    return 0.5 * math.atan2(2 * b, a - c)
