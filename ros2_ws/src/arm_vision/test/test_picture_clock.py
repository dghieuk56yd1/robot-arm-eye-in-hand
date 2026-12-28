"""PictureClock against a camera that stamps its pictures like usb_cam 0.8.1: 0..1 s too old."""
import random

from arm_vision.picture_clock import CAMERA_DELAY, PictureClock


def errors(clock, shift, start=1000.0, seconds=6.0, fps=30, late=0.008, stuck=0.0):
    """Pictures arrive CAMERA_DELAY + 0..late s after they were taken, one in five `stuck` s later. -> error (s) of each"""
    rng, out = random.Random(1), []
    for k in range(int(seconds * fps)):
        taken = start + k / fps
        arrival = taken + CAMERA_DELAY + rng.uniform(0, late) + (stuck if rng.random() < 0.2 else 0.0)
        out.append(clock(taken - shift, arrival) - taken)
        assert out[-1] <= arrival - taken + 1e-9          # no picture comes from the future
    return out


def test_every_shift_of_the_driver_is_removed():
    for shift in (0.0, 0.03, 0.27, 0.64, 0.999):
        assert max(abs(e) for e in errors(PictureClock(), shift)[30:]) < 0.002


def test_pictures_that_come_late_do_not_count():
    assert max(abs(e) for e in errors(PictureClock(), 0.4, stuck=0.1)[30:]) < 0.002


def test_right_again_after_the_camera_was_restarted():
    clock = PictureClock()
    errors(clock, 0.9)
    for start, shift in ((1010.0, 0.1), (1020.0, 0.7)):
        assert max(abs(e) for e in errors(clock, shift, start=start)[30:]) < 0.002


def test_clock_of_the_computer_was_set_again():
    clock = PictureClock()
    errors(clock, 0.5)
    for start, shift in ((1008.0, 2.5), (1012.0, 0.5)):   # the stamps go on, the clock jumps by 2 s and back
        assert max(abs(e) for e in errors(clock, shift, start=start)[110:]) < 0.002
