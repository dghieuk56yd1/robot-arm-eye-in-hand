"""Pure-python target locking logic (no ROS / ultralytics imports, unit-testable)."""
from dataclasses import dataclass
from typing import Dict, List, Optional, Set


@dataclass
class Track:
    track_id: int
    cls_name: str
    conf: float
    cx: float
    cy: float
    w: float
    h: float
    axis: float = float("nan")  # image angle of the long axis (rad), nan = round / unknown


def inside_ignored(t: Track, boxes: List[float], min_part: float = 0.7) -> bool:
    """True if at least `min_part` of the box of `t` lies in one of the image areas `boxes`
    ([x1, y1, x2, y2, x1, ...] px), e.g. where the camera always sees the robot's own fingers."""
    area = max(t.w * t.h, 1e-6)
    for i in range(0, len(boxes) - 3, 4):
        x1, y1, x2, y2 = boxes[i:i + 4]
        w = min(t.cx + t.w / 2, x2) - max(t.cx - t.w / 2, x1)
        h = min(t.cy + t.h / 2, y2) - max(t.cy - t.h / 2, y1)
        if w > 0 and h > 0 and w * h / area >= min_part:
            return True
    return False


class ClassVote:
    """Steady class name per track: YOLO's name can flip from frame to frame (orange <-> sports
    ball, bottle <-> vase). Among the wanted classes the one with the highest summed confidence wins."""

    def __init__(self, wanted: Set[str]):
        self.wanted = wanted
        self.votes: Dict[int, Dict[str, float]] = {}

    def name(self, track_id: int, seen: str, conf: float) -> str:
        if seen in self.wanted:
            v = self.votes.setdefault(track_id, {})
            v[seen] = v.get(seen, 0.0) + conf
        v = self.votes.get(track_id)
        return max(v, key=v.get) if v else seen

    def forget(self, live: Set[int], limit: int = 500) -> None:
        if len(self.votes) > limit:
            self.votes = {k: v for k, v in self.votes.items() if k in live}


class TargetSelector:
    """Keep following one ByteTrack ID.

    When the locked ID disappears, the tracker may have given the same object a new ID.
    Objects that were visible TOGETHER with the locked one are other objects and never
    take over its lock early. A NEW ID takes over at once if it appears close to where the
    locked one was last seen, or after `far_frames` pictures if it is the only new ID in view.
    Otherwise wait `lost_timeout`, then prefer new IDs over the objects seen alongside.
    If the lock went to something far away and the old ID comes back within 3 s, that was a wrong
    detection: the lock goes back.
    """

    def __init__(self, image_w: int, image_h: int, lost_timeout: float = 1.0,
                 handover_frac: float = 0.15, far_frames: int = 8):
        self.image_w = image_w
        self.image_h = image_h
        self.lost_timeout = lost_timeout
        self.handover_px = handover_frac * image_w
        self.far_frames = far_frames
        self.reset()

    def reset(self) -> None:
        self.locked_id: Optional[int] = None
        self._last: Optional[Track] = None
        self._last_seen: float = -1e9
        self._others: Set[int] = set()  # IDs seen in the same frame as the locked one
        self._far: Dict[int, int] = {}  # new IDs far away -> pictures they were seen in
        self._before: Optional[int] = None  # ID that lost the lock to something far away, since when
        self._before_t: float = -1e9

    def _lock(self, t: Track, now: float, tracks: List[Track]) -> Track:
        if t.track_id != self.locked_id:
            self._others, self._far = set(), {}
        self.locked_id = t.track_id
        self._last = t
        self._last_seen = now
        self._others |= {o.track_id for o in tracks if o.track_id != t.track_id}
        return t

    def _dist2(self, t: Track) -> float:
        return (t.cx - self._last.cx) ** 2 + (t.cy - self._last.cy) ** 2

    def _handover(self, tracks: List[Track]) -> Optional[Track]:
        if self._last is None:
            return None
        new = [t for t in tracks if t.track_id not in self._others]
        lim = self.handover_px + 0.5 * max(self._last.w, self._last.h)
        near = [t for t in new if self._dist2(t) < lim * lim]
        if near:
            return min(near, key=self._dist2)
        if len(new) == 1:   # moved far (picked up); everything else in view is a known other object
            n = self._far[new[0].track_id] = self._far.get(new[0].track_id, 0) + 1
            if n >= self.far_frames:
                return new[0]
        return None

    def _score(self, t: Track) -> float:
        # prefer confident, large, centred detections
        dx = (t.cx - self.image_w / 2) / self.image_w
        dy = (t.cy - self.image_h / 2) / self.image_h
        area = (t.w * t.h) / (self.image_w * self.image_h)
        return t.conf + 2.0 * area - (dx * dx + dy * dy)

    def _leave(self, now: float) -> None:
        if now - self._before_t > 3.0:
            self._before = self.locked_id
        self._before_t = now

    def update(self, tracks: List[Track], now: float) -> Optional[Track]:
        if self._before is not None and now - self._before_t < 3.0:
            for t in tracks:
                if t.track_id == self._before:
                    self._before = None
                    return self._lock(t, now, tracks)
        if self.locked_id is not None:
            for t in tracks:
                if t.track_id == self.locked_id:
                    return self._lock(t, now, tracks)
            same = self._handover(tracks)
            if same is not None:                       # same object, new tracker ID
                if self._far.get(same.track_id):
                    self._leave(now)
                return self._lock(same, now, tracks)
            if now - self._last_seen < self.lost_timeout:
                return None  # temporarily lost, keep the lock
            new = [t for t in tracks if t.track_id not in self._others]
            if tracks:
                self._leave(now)
            self.locked_id = None
            if new:
                return self._lock(max(new, key=self._score), now, tracks)

        if not tracks:
            return None
        return self._lock(max(tracks, key=self._score), now, tracks)
