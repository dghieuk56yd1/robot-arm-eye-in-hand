"""When was a picture really taken? The arm needs to know it to within a few ms: it looks up where it stood then."""
from collections import deque

CAMERA_DELAY = 0.025   # s from taking a picture to receiving it here, at best (measured 2026-12-28)


class PictureClock:
    """usb_cam 0.8.1 loses the fraction of a second when it starts (get_epoch_time_shift_us divides tv_usec
    by 1000), so all its time stamps are 0..1 s too old, another amount at every start. The arm then looked
    up its pose at the wrong moment, took its own movement for a running object and swung after it. The
    spacing of the stamps is right: only the shift is corrected, from the pictures of the last seconds that
    came through fastest."""

    def __init__(self, delay: float = CAMERA_DELAY, window: int = 100):
        self.delay = delay
        self.ages = deque(maxlen=window)       # s between stamp and arrival
        self.last = None

    def __call__(self, stamp: float, arrival: float) -> float:
        """Time (s) the picture was taken, from its time stamp and its arrival (s)."""
        if self.last is not None and not 0.0 <= stamp - self.last < 1.0:
            self.ages.clear()                  # camera restarted: new shift
        self.last = stamp
        self.ages.append(arrival - stamp)
        return min(stamp + min(self.ages) - self.delay, arrival)
