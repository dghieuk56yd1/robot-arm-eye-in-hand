import numpy as np

from arm_ibvs.jerks import JerkLog


def drive(log, t0, t1, speed, q=None):
    """The base turns with speed(t) rad/s, 30 steps per second. -> last joint positions"""
    q = np.zeros(5) if q is None else q
    for i in range(int(round((t1 - t0) * 30))):
        t = t0 + i / 30
        q = q + np.array([speed(t) / 30, 0, 0, 0, 0])
        log.step(t, q, 0.02, True)
    return q


def test_smooth_movement_is_not_blamed_on_the_program():
    log = JerkLog(0.0)
    drive(log, 0.0, 4.0, lambda t: 0.4 * np.sin(t))
    log.event(3.0, "lost")                         # lost it, but the arm went on evenly
    assert "êm" in log.key(4.0) and log.keys[0][1] == "smooth"
    assert "servo, dây" in log.summary()


def test_sudden_stop_is_explained_by_what_happened():
    for cause in ("lost", "place", None):
        log = JerkLog(0.0)
        q = drive(log, 0.0, 3.0, lambda t: 0.5)
        if cause:
            log.event(3.0, cause)
        drive(log, 3.0, 4.0, lambda t: 0.0, q)
        log.key(4.0)
        assert log.keys[0][1] == (cause or "move")
    assert "1 lần giật" in log.summary() and "SPEED=0.6" in log.summary()


def test_frozen_computer_comes_first():
    log = JerkLog(0.0)
    q = drive(log, 0.0, 3.0, lambda t: 0.2)
    log.event(3.0, "lost")
    drive(log, 3.4, 4.0, lambda t: 0.2, q)         # nothing for 0.4 s
    assert "khựng" in log.key(4.0) and log.count["pc"] == 1


def test_summary_is_one_line_with_the_numbers():
    log = JerkLog(0.0)
    drive(log, 0.0, 2.0, lambda t: 0.0)
    assert log.summary().startswith("KẾT LUẬN: 0 lần giật") and "\n" not in log.summary()
