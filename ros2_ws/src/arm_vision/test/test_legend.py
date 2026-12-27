import numpy as np

from arm_vision.legend import ROW, Legend


def test_picture_gets_a_strip_and_stays_the_same():
    frame, legend = np.full((480, 640, 3), 90, np.uint8), Legend()
    out = legend.under(frame, "AI", "Hệ số do AI chọn: 1,8")
    if legend.font is None:                        # no fonts on this computer: the picture alone
        assert out is frame
        return
    assert out.shape == (480 + 3 * ROW, 640, 3) and (out[:480] == frame).all()
    empty = legend.under(frame, "AI", "")
    assert (empty[:480 + 2 * ROW] == out[:480 + 2 * ROW]).all() and (empty != out).any()


def test_works_without_a_font():
    legend, frame = Legend(), np.zeros((480, 640, 3), np.uint8)
    legend.font = None
    assert legend.under(frame, "AI", "text") is frame
