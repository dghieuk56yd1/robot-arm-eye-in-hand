from arm_vision.target_selector import TargetSelector, Track


def _t(i, cx=320, cy=240, conf=0.9):
    return Track(i, "cup", conf, cx, cy, 50, 50)


def test_locks_best_and_keeps_id():
    s = TargetSelector(640, 480, lost_timeout=1.0)
    assert s.update([_t(1, cx=50), _t(2)], 0.0).track_id == 2
    # better-looking object appears: still keep the lock
    assert s.update([_t(2, cx=600, conf=0.5), _t(3)], 0.1).track_id == 2


def test_lost_then_relock_after_timeout():
    s = TargetSelector(640, 480, lost_timeout=1.0)
    s.update([_t(1)], 0.0)
    two_far = [_t(5, cx=600, cy=440), _t(6, cx=40, cy=40, conf=0.5)]
    assert s.update(two_far, 0.5) is None   # two far candidates: still waiting for id 1
    assert s.update(two_far, 1.6).track_id == 5


def test_empty():
    assert TargetSelector(640, 480).update([], 0.0) is None


def test_new_id_same_object_keeps_lock():
    s = TargetSelector(640, 480, lost_timeout=2.0)
    a = Track(1, "bottle", 0.8, 300, 200, 80, 40)
    assert s.update([a], 0.0).track_id == 1
    # tracker re-numbers the same bottle (moved 10 px); another bottle far away
    b = Track(7, "bottle", 0.5, 310, 205, 80, 40)
    far = Track(8, "bottle", 0.9, 600, 450, 80, 40)
    got = s.update([far, b], 0.1)
    assert got.track_id == 7 and s.locked_id == 7
    # an object that was visible alongside the locked one does not take over, even nearby
    s2 = TargetSelector(640, 480, lost_timeout=2.0)
    other = Track(5, "bottle", 0.5, 380, 200, 80, 40)
    s2.update([a, other], 0.0)
    assert s2.locked_id == 1
    assert s2.update([other], 0.1) is None


def test_only_one_of_class_moved_far_relocks_soon():
    s = TargetSelector(640, 480, lost_timeout=2.0)
    s.update([_t(1, cx=100, cy=100)], 0.0)
    got = [s.update([_t(9, cx=600, cy=440)], 0.05 * i) for i in range(1, 9)]
    assert got[:7] == [None] * 7 and got[7].track_id == 9


def test_wrong_detection_far_away_does_not_take_the_lock():
    s = TargetSelector(640, 480, lost_timeout=2.0)
    ball, wrong = _t(1, cx=100, cy=100), _t(9, cx=600, cy=440, conf=0.3)
    s.update([ball], 0.0)
    assert all(s.update([wrong], 0.05 * i) is None for i in range(1, 6))
    assert s.update([ball], 0.3).track_id == 1
    # the ball is hidden for longer: the lock leaves, but comes back with the ball
    for i in range(20):
        last = s.update([wrong], 0.35 + 0.05 * i)
    assert last.track_id == 9
    assert s.update([ball, wrong], 1.5).track_id == 1


def test_moving_locked_bottle_does_not_jump_to_the_other():
    s = TargetSelector(640, 480, lost_timeout=2.0)
    a = Track(1, "bottle", 0.9, 320, 240, 60, 120)
    b = Track(2, "bottle", 0.6, 450, 240, 60, 120)   # other bottle, close by
    assert s.update([a, b], 0.0).track_id == 1
    assert s.update([a, b], 0.05).track_id == 1
    # bottle 1 is picked up: not detected for a while, only bottle 2 visible
    assert s.update([b], 0.1) is None
    assert s.update([b], 1.0) is None
    # put down elsewhere with a new ID -> lock follows it (after 8 pictures), not bottle 2
    c = Track(3, "bottle", 0.7, 550, 100, 60, 120)
    assert [s.update([b, c], 1.2 + 0.05 * i) for i in range(7)] == [None] * 7
    assert s.update([b, c], 1.6).track_id == 3


def test_after_timeout_prefers_new_id():
    s = TargetSelector(640, 480, lost_timeout=1.0)
    a = Track(1, "bottle", 0.9, 320, 240, 60, 120)
    b = Track(2, "bottle", 0.6, 120, 240, 60, 120)
    assert s.update([a, b], 0.0).track_id == 1
    c = Track(3, "bottle", 0.4, 600, 440, 60, 120)
    d = Track(4, "bottle", 0.4, 40, 440, 60, 120)
    assert s.update([b, c, d], 0.5) is None            # two new far candidates: wait
    assert s.update([b, c, d], 1.6).track_id in (3, 4)  # not the bottle seen alongside


def test_own_gripper_is_ignored_but_not_the_bottle():
    from arm_vision.target_selector import inside_ignored
    boxes = [0.0, 380.0, 190.0, 480.0, 595.0, 435.0, 640.0, 480.0]
    assert inside_ignored(Track(67, "cup", 0.35, 87, 437, 173, 87), boxes)       # finger, from the log
    assert not inside_ignored(Track(1, "bottle", 0.6, 405, 335, 190, 290), boxes)  # bottle at pre-grasp
    assert not inside_ignored(Track(2, "bottle", 0.6, 150, 360, 120, 230), boxes)  # partly over a finger
    assert not inside_ignored(Track(3, "bottle", 0.6, 20, 20, 30, 30), [0.0])      # disabled


def test_class_vote_keeps_a_steady_name():
    from arm_vision.target_selector import ClassVote
    v = ClassVote({"bottle", "orange", "sports ball"})
    assert v.name(1, "orange", 0.8) == "orange"
    assert v.name(1, "sports ball", 0.4) == "orange"     # one weaker flip changes nothing
    assert v.name(1, "apple", 0.9) == "orange"           # unwanted name on a wanted track
    assert v.name(1, "sports ball", 0.7) == "sports ball"
    assert v.name(2, "cup", 0.9) == "cup"
