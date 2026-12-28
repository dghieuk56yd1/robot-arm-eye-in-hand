#!/usr/bin/env python3
"""Trains the neural network that chooses the gain of the control law (arm_ibvs/gain.py).

  python3 tools/train_gain.py          about 6 minutes on a CPU; no robot, camera or graphics card needed

Nobody can say which gain is right at every moment, so there are no right answers to learn from. The network finds
out by trying (reinforcement learning, evolution strategies):
  1. it learns to copy the fuzzy rules of speed.py, to start with something sensible;
  2. again and again 64 slightly changed copies of it steer 4096 simulated arms after made-up hand movements. Changes
     that keep the object nearer to the aim with softer movements are strengthened, the others dropped.
The simulated arm has the faults of the real one (late pictures, 10 to 28 per second, with errors and gaps; slow
servos, play, a springy base) and the filter, the network that looks ahead and the speed limits of ibvs_node.py.
The result is only saved if it beats both the fuzzy rules and the network in use, on movements it has never seen."""
import argparse
import os
import sys
import time
from multiprocessing import Pool
from pathlib import Path

os.environ.setdefault("OMP_NUM_THREADS", "1")       # one core per worker
os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")
import numpy as np  # noqa: E402
import yaml  # noqa: E402

REPO = Path(__file__).resolve().parent.parent
sys.path[:0] = [str(REPO / "tools"), str(REPO / "ros2_ws/src/arm_ibvs")]
from arm_ibvs.gain import START, inputs, to_gain  # noqa: E402
from arm_ibvs.predictor import AHEAD, LIMIT, Predictor, features, sigmoid  # noqa: E402
from arm_ibvs.speed import degrees_of  # noqa: E402
from train_predictor import DT as HAND_DT, NOISE, hand, tremble  # noqa: E402

CONFIG = REPO / "ros2_ws/src/arm_ibvs/config"
SET = yaml.safe_load(open(CONFIG / "ibvs.yaml"))["ibvs_node"]["ros__parameters"]
LOOK = Predictor(str(CONFIG / "predictor.npz"))
for name in ("w_in", "w_h", "b_in", "b_h", "w1", "b1", "w2", "b2"):
    setattr(LOOK, name, getattr(LOOK, name).astype(np.float32))
SECONDS, DT, PARTS = 9.0, 1.0 / SET["rate"], 3      # the arm itself is computed in 3 parts per step
STEP, STEPS = DT / PARTS, int(SECONDS * SET["rate"])
HIDDEN, NETS, SCENES = 12, 64, 64                   # neurons; copies and movements per round
F = np.float32                                      # twice as fast as ordinary numbers
CLOSE, SOFT, SEEN, WORSE = 2.0, 1.5, 8.0, 4.0       # what counts how much, see cost()


# ---------------------------------------------------------------- the simulated arms
class Scenes:
    """Made-up situations, one per seed: an object, and an arm and a camera with their own faults."""

    def __init__(self, seeds):
        made = [self.make(np.random.default_rng(s)) for s in seeds]
        self.n, n = len(made), max(len(m[2]) for m in made)
        self.kind = np.array([m[0] for m in made])
        self.object = np.stack([m[1] for m in made], -1).astype(F)           # (time, x and y and lift, scene)
        self.errors = np.stack([np.pad(m[2], ((0, n - len(m[2])), (0, 0))) for m in made], -1).astype(F)
        self.found = np.stack([np.pad(m[3], (0, n - len(m[3]))) for m in made], -1)
        self.arm = {k: np.array([m[4][k] for m in made], F) for k in made[0][4]}

    @staticmethod
    def make(rng):
        u, n = rng.uniform, int(SECONDS / HAND_DT) + 100
        kind = rng.choice(["still", "grasp", "moving"], p=[0.15, 0.20, 0.65])
        x, lift = np.zeros((n, 2)), np.zeros(n)
        while kind == "moving":
            x = hand(rng, n)
            top = np.percentile(np.linalg.norm(np.gradient(x, HAND_DT, axis=0), axis=1), 97)
            if top > 0.01:                           # as fast as wanted: 4 to 45 cm/s, the arm can do about 20
                rate = min(np.exp(u(np.log(0.04), np.log(0.45))) / top, 3.0)
                x = np.stack([np.interp(np.arange(n) * rate, np.arange(n), c) for c in x.T], 1)
                if rng.random() < 0.6:               # the hand also moves up and down, 2 to 14 cm above the table.
                    way, middle = u(0, 2 * np.pi), u(0.03, 0.10)             # Seen at a slant that looks like
                    lift = middle + 0.05 * np.tanh(x @ [np.cos(way), np.sin(way)] * u(0, 1) / 0.05)     # in or out
                    lift = u(0.5, 1.2) * np.maximum(lift, 0.02)
                x[:, 0] = 0.09 * np.tanh(x[:, 0] / 0.09)                     # stays within reach
                break
        if kind != "grasp":
            x = x + tremble(rng, n)
        t = np.arange(STEPS * PARTS + 1) * STEP
        x = np.column_stack([x + [u(0.22, 0.32), 0.0], lift])
        place = np.stack([np.interp(t, np.arange(n) * HAND_DT, c) for c in x.T], 1)
        fps, size = u(10, 28), np.exp(u(np.log(0.0004), np.log(0.003)))      # pictures: rate, error (m)
        errors, drift = rng.normal(0, size, (int(SECONDS * fps) + 3, 2)), np.zeros(2)
        slow = size * u(0, 1.5)
        for e in errors:                             # a box that is off stays off for a while
            drift = 0.8 * drift + 0.6 * rng.normal(0, slow, 2)
            e += drift
        found = rng.random(len(errors)) >= rng.choice([0.0, 0.05, 0.3, 0.5])
        way, off = u(0, 2 * np.pi), u(0.01, 0.07)    # where it is at first, seen from the aim
        return kind, place, errors, found, dict(
            fps=fps, delay=u(0.06, 0.15), phase=u(0.0, 0.05),
            off_x=off * np.cos(way), off_y=0.8 * off * np.sin(way), height=u(0.04, 0.09) if kind == "grasp" else 0.0,
            down_at=u(2.0, 3.0) if kind == "grasp" else 99.0,
            patience=SET["target_timeout"] if kind == "grasp" else SET["follow_lost"],
            moveit=u(0.02, 0.06), servo=u(0.03, 0.08),                       # s they are behind
            swing=rng.choice([0, 1]) * u(0.3, 1.0), swing_w=2 * np.pi * u(1.5, 4.0), swing_d=u(0.08, 0.25),
            play=rng.choice([0, 1]) * np.radians(u(0, 0.8)),
            joints=u(1.2, 1.9),                      # rad/s of the fastest joint for 1 m/s away from the base
            view_x=u(0.05, 0.12), view_y=u(0.035, 0.09))                     # m from the middle to the edge


class Filters:
    """MotionFilter (speed.py) and Predictor (predictor.py) for n arms at once; last axis = arm."""

    def __init__(self, n):
        self.pos, self.vel, self.seen_at = np.zeros((3, 2, n), F)
        self.cov = np.zeros((3, n), F)               # place-place, place-speed, speed-speed
        self.t, self.jitter = np.full(n, -9.0, F), np.full(n, 0.002, F)
        self.count = np.zeros(n, int)
        self.h, self.known = np.zeros((n, len(LOOK.w_h[0])), F), np.zeros(n, int)

    def update(self, t, place, new):
        """Pictures taken at the times `t` show the objects at `place`. new: which arms got one"""
        dt = t - self.t
        first, more = new & (dt > 1.0), new & (dt <= 1.0)
        a, b, c = self.cov
        q = SET["hand_accel"] ** 2
        a, b, c = a + 2 * dt * b + dt ** 2 * c + q * dt ** 4 / 4, b + dt * c + q * dt ** 3 / 2, c + q * dt ** 2
        ka, kb = a / (a + NOISE ** 2), b / (a + NOISE ** 2)
        error = place - (self.pos + self.vel * dt)
        self.jitter[more] += 0.15 * (np.minimum(np.hypot(*error), 0.03) - self.jitter)[more]
        self.pos = np.where(more, self.pos + self.vel * dt + ka * error, np.where(first, place, self.pos))
        self.vel = np.where(more, self.vel + kb * error, np.where(first, 0.0, self.vel))
        self.cov = np.where(more, [(1 - ka) * a, (1 - ka) * b, c - kb * b],
                            np.where(first, np.array([[NOISE ** 2], [0.0], [0.05 ** 2]], F), self.cov))
        some, h = np.flatnonzero(more), self.h[more]
        x = features(place - self.seen_at, dt, error, self.vel)[:, some].T
        i, j = np.split(x @ LOOK.w_in.T + LOOK.b_in, 3, 1), np.split(h @ LOOK.w_h.T + LOOK.b_h, 3, 1)
        reset, keep = sigmoid(i[0] + j[0]), sigmoid(i[1] + j[1])
        self.h[some] = (1.0 - keep) * np.tanh(i[2] + reset * j[2]) + keep * h
        self.h[first] = 0.0
        self.known = np.where(first, 0, self.known + more)
        self.count = np.where(first, 1, self.count + more)
        self.seen_at = np.where(new, place, self.seen_at)
        self.t = np.where(new, t, self.t)

    def ahead(self, t, moving):
        """Expected place and speed at time `t`"""
        tau = np.clip(t - self.t, 0.0, AHEAD)
        a = np.tanh(np.column_stack([self.h, tau / AHEAD]) @ LOOK.w1.T + LOOK.b1)
        y = np.tanh(a @ LOOK.w2.T + LOOK.b2).T
        slope = (((1.0 - a * a) * LOOK.w1[:, -1]) @ LOOK.w2.T).T / AHEAD
        on = moving * (self.known >= 3)
        return (self.pos + moving * self.vel * np.clip(t - self.t, 0.0, 0.6) + on * LIMIT * y,
                moving * self.vel + on * LIMIT * (1.0 - y * y) * slope)


def follow(s, gain, nets=1):
    """`nets` x s.n arms follow their objects with the control law of ibvs_node.py. An arm is described by three
    axes: angle of the base (rad), distance from the base (m), height above the place to grasp (m).
    gain: (what the network is told, distance, speed of the object) -> gains"""
    n, scene = nets * s.n, np.tile(np.arange(s.n), nets)
    a = {k: v[scene] for k, v in s.arm.items()}
    one = np.ones(n, F)
    rad = np.stack([one, a["joints"], 4.7 * one])                            # rad/s of a joint per unit of the axis
    r0 = s.object[0, 0, scene] + s.object[0, 2, scene]
    told = np.stack([-a["off_y"] / r0, r0 - a["off_x"], a["height"]])        # where ros2_control has got to
    law, servo, base, tower = told.copy(), told.copy(), told[0].copy(), told[0].copy()   # ESP32, servo, play, swinging
    law_v, wish, going = np.zeros((3, 3, n), F)      # speed after the motion law; rad/s asked for, and done
    tower_v, last = 0 * one, START * one
    acc = np.array([min(SET["jog_acc"][i], 0.9 * np.radians(SET["servo_accel"][i])) * DT for i in (0, 1, 1)], F)[:, None]
    top = [min(SET["max_joint_vel"], 0.9 * np.radians(SET["servo_speed"][i])) for i in (0, 1)]
    law_acc = np.radians([SET["servo_accel"][i] for i in (0, 1, 1)], dtype=F)[:, None] / rad * STEP
    law_max = np.radians([SET["servo_speed"][i] for i in (0, 2, 2)], dtype=F)[:, None] / rad
    kept, lag = 32, int(round(SET["arm_lag"] / STEP))                        # the last 32 parts, for the late pictures
    thought, measured, visible = np.repeat(told[None], kept, 0), np.zeros((kept, 3, n), F), np.zeros((kept, n), bool)
    f, picture, seen, lifted, j = Filters(n), np.full(n, -1), -9 * one, 0 * one, 0
    still, slow = SET["still_fast"][:2]
    head, miss, out = np.zeros((STEPS, 3, n), F), np.zeros((STEPS, n), F), np.zeros((STEPS, n), bool)
    for k in range(STEPS):
        t = k * DT
        # ---- pictures that have arrived
        i = np.floor((t - a["delay"] - a["phase"]) * a["fps"]).astype(int)
        new, picture, i = i > picture, np.maximum(i, picture), np.maximum(i, 0)
        taken = a["phase"] + i.astype(F) / a["fps"]
        h = (j - np.clip(np.round((t - taken) / STEP).astype(int), 0, kept - 1)) % kept
        new &= visible[h, np.arange(n)] & s.found[i, scene]
        x, y, lift = measured[h, :, np.arange(n)].T
        noise = s.errors[i, :, scene].T
        smooth = lifted + 0.2 * (lift + 3 * noise[0] * np.sign(lift) - lifted)    # its size tells how high it is held
        lifted = np.where(new, np.where(t - seen > 1.0, lift, smooth), lifted)
        f.update(taken, np.stack([x, y]) * (1.0 - lifted / np.maximum(np.hypot(x, y), 0.05)) + noise, new)
        seen = np.where(new, t, seen)
        # ---- ibvs_node.py: where to aim, how fast
        speed = np.hypot(*f.vel)
        moving = np.clip((speed - still) / (slow - still), 0.0, 1.0)
        aim, v = f.ahead(t + SET["look_ahead"], moving)
        c, d = np.cos(told[0]), np.sin(told[0])
        down = t >= a["down_at"]
        error = np.stack([c * aim[1] - d * aim[0], c * aim[0] + d * aim[1] + lifted - told[1],
                          np.where(down, -told[2], 0.0)])
        v = np.stack([c * v[1] - d * v[0], c * v[0] + d * v[1], 0 * one])
        own = wish / rad * np.stack([told[1], one, one])                     # m/s
        distance = np.sqrt((error ** 2).sum(0)) + 1e-6
        x = inputs(distance, speed, (v * error).sum(0) / distance, (own * error).sum(0) / distance,
                   np.clip(t - f.t, 0.0, 0.6), f.jitter, np.abs(wish[0]) / top[0], last)
        ready = (t - seen < a["patience"]) & (f.count >= 3)
        last = np.where(ready, gain(x, distance, speed), START)
        w = (last * error + v) * rad / np.stack([np.maximum(told[1], 0.1), one, one])
        load = np.maximum(np.abs(w[0]) / top[0], (np.abs(w[1]) * (one + down) + np.abs(w[2])) / top[1])
        w = w * ready * np.minimum(1.0, 1.0 / np.maximum(load, 1e-9))
        change = w - wish
        wish = wish + change * np.minimum(1.0, (acc / np.maximum(np.abs(change), 1e-9)).min(0))
        going = going + (wish - going) * DT / (DT + a["moveit"])
        # ---- the arm
        for part in range(PARTS):
            j = (j + 1) % kept
            told = told + going / rad * STEP
            left = told - law                        # the motion law in the ESP32 (motion.h)
            want = np.sign(left) * np.minimum(np.sqrt(2 * law_acc / STEP * np.abs(left)), law_max)
            law_v = np.clip(want, law_v - law_acc, law_v + law_acc)
            there = (law_v * left >= 0) & (np.abs(law_v) * STEP >= np.abs(left))
            law_v = np.where(there, left / STEP, law_v)
            law = np.where(there, told, law + law_v * STEP)
            servo = servo + (law - servo) * STEP / a["servo"]
            tower_v = tower_v + STEP * (a["swing_w"] ** 2 * (servo[0] - tower) - 2 * a["swing_d"] * a["swing_w"] * tower_v)
            tower = tower + STEP * tower_v
            base = np.clip(base, servo[0] - a["play"], servo[0] + a["play"])
            angle = base + a["swing"] * (tower - servo[0])                   # where the camera really looks
            x, y, lift = s.object[k * PARTS + part + 1][:, scene]
            r, turn = np.hypot(x, y) + lift, np.arctan2(y, x)
            thought[j] = law                         # the node takes the arm to be here, arm_lag ago
            arm = thought[(j - lag) % kept]
            out_there, turned = r + arm[1] - servo[1], turn + arm[0] - angle
            measured[j] = out_there * np.cos(turned), out_there * np.sin(turned), lift
            side, far = r * np.sin(turn - angle), r * np.cos(turn - angle) - servo[1]
            visible[j] = (np.abs(side) < a["view_x"]) & (np.abs(far) < a["view_y"])
        miss[k] = np.sqrt(side ** 2 + far ** 2 + np.where(down, servo[2], 0.0) ** 2)
        out[k], head[k] = ~visible[j], [0.72 * r0 * angle, 0.5 * servo[1], servo[2]]
    # ---- how good was it? The first half second does not count
    q, m = head, int(0.5 / DT)
    q = (q[2:] + q[1:-1] + q[:-2]) / 3
    q = np.sqrt(((q[2:] - 2 * q[1:-1] + q[:-2]) ** 2).sum(1)) / DT ** 2      # m/s^2 of the camera
    q = ((q[2:] + q[1:-1] + q[:-2]) / 3)[m:]
    jerks = (np.diff((q > 0.25).astype(int), axis=0) == 1).sum(0) * 60 / (SECONDS - 0.5)
    return {name: v.reshape(nets, s.n) for name, v in dict(
        miss=100 * miss[m:].mean(0), far=100 * np.sqrt((miss[m:] ** 2).mean(0)), rough=100 * np.sqrt((q ** 2).mean(0)),
        jerks=jerks, out=100 * out[m:].mean(0)).items()}


# ---------------------------------------------------------------- the network and how it learns
WEIGHTS = 8 * HIDDEN + 2 * HIDDEN + 1


def split(w):
    """One row of numbers per network -> its layers, named as in gain.npz"""
    a, b, c = 8 * HIDDEN, 9 * HIDDEN, 10 * HIDDEN
    return dict(w1=w[..., :a].reshape(w.shape[:-1] + (8, HIDDEN)), b1=w[..., a:b], w2=w[..., b:c], b2=w[..., c])


def nets(w):
    """The gains chosen by many networks at once, each for its own arms"""
    p = split(w)

    def gain(x, *_):
        x = x.reshape(len(w), -1, 8)
        h = np.tanh(x @ p["w1"] + p["b1"][:, None])
        return to_gain(np.einsum("nsh,nh->ns", h, p["w2"]) + p["b2"][:, None]).ravel()
    return gain


def fuzzy(_, distance, speed):
    rules = np.reshape(SET["speed_rules"], (3, 3))
    return np.einsum("in,ij,jn->n", degrees_of(distance, SET["near_far"]), rules, degrees_of(speed, SET["still_fast"]))


def copy_fuzzy(rng):
    """Ordinary learning from examples: what do the fuzzy rules do in the situations they get into?"""
    seen, told = [], []

    def spy(x, distance, speed):
        seen.append(x)
        told.append(fuzzy(x, distance, speed))
        return told[-1]
    follow(Scenes(range(10 ** 6, 10 ** 6 + 256)), spy)
    x, y = np.concatenate(seen), np.concatenate(told)
    low, high = to_gain(-50.0), to_gain(50.0)
    y = np.log(y / low) / np.log(high / low)
    y = np.log(y / (1.0 - y))                        # what the last neuron has to say
    w = np.concatenate([rng.normal(0, 0.5, 9 * HIDDEN), np.zeros(HIDDEN + 1)])
    m, v = np.zeros(WEIGHTS), np.zeros(WEIGHTS)
    for i in range(1, 3001):
        some = rng.integers(0, len(x), 512)
        p = split(w)
        h = np.tanh(x[some] @ p["w1"] + p["b1"])
        e = (h @ p["w2"] + p["b2"] - y[some]) / len(some)
        d = np.outer(e, p["w2"]) * (1.0 - h * h)
        w, m, v = adam(w, np.concatenate([(x[some].T @ d).ravel(), d.sum(0), h.T @ e, [e.sum()]]), m, v, i,
                       0.01 * (1 - i / 3001), 0.999)
    return w


def adam(w, slope, m, v, i, rate, b=0.99):
    m, v = 0.9 * m + 0.1 * slope, b * v + (1 - b) * slope ** 2
    return w - rate * (m / (1 - 0.9 ** i)) / (np.sqrt(v / (1 - b ** i)) + 1e-8), m, v


def cost(new, old):
    """How good (small) are the runs `new`, seen against the fuzzy rules `old` on the same movements?"""
    miss, was = new["far"] / (old["far"] + 1.0), old["far"] / (old["far"] + 1.0)     # far away counts most, 1 mm hardly
    return (CLOSE * miss + SOFT * new["rough"] / (old["rough"] + 1.0) + SEEN * (new["out"] - old["out"]) / 100
            + WORSE * np.maximum(miss - was, 0.0)).mean(1)


def trial(job):
    w, seeds = job
    s = Scenes(seeds)
    old = follow(s, fuzzy)
    return cost(follow(s, nets(w), len(w)), old), cost(old, old)[0]


def test(job):
    w, seeds = job
    s = Scenes(seeds)
    return s.kind, follow(s, fuzzy), [follow(s, nets(x[None])) for x in w]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--minutes", type=float, default=5.0)
    ap.add_argument("--new", action="store_true", help="start from the fuzzy rules, not from the network in use")
    ap.add_argument("--out", default=str(CONFIG / "gain.npz"))
    a = ap.parse_args()
    first = int(time.time())                         # other movements every time it is started
    rng, cores = np.random.default_rng(first), min(os.cpu_count() or 1, 16)
    used = None
    if os.path.exists(a.out):
        u = np.load(a.out)
        used = np.concatenate([u[k].ravel() for k in ("w1", "b1", "w2", "b2")])
    w = used if used is not None and not a.new else copy_fuzzy(rng)
    m, v, t0, i, spread, best = np.zeros(WEIGHTS), np.zeros(WEIGHTS), time.time(), 0, 0.06, []
    print("Mạng tự thử trong mô phỏng, mỗi lượt 4096 lần bám vật. Điểm càng nhỏ càng tốt:", flush=True)
    with Pool(cores) as pool:
        while (done := (time.time() - t0) / (60 * a.minutes)) < 1.0:
            i += 1
            dice = rng.standard_normal((NETS // 2, WEIGHTS))
            tries = np.concatenate([w + spread * dice, w - spread * dice])
            seeds = range(first + i * SCENES, first + (i + 1) * SCENES)
            order = [range(c, NETS, cores) for c in range(cores)]
            points = np.empty(NETS)
            for part, (p, rules) in zip(order, pool.map(trial, [(tries[list(o)], seeds) for o in order])):
                points[list(part)] = p
            rank = np.argsort(np.argsort(points)) / (NETS - 1) - 0.5         # only the order counts
            slope = ((rank[:NETS // 2] - rank[NETS // 2:])[:, None] * dice).mean(0) / spread
            w, m, v = adam(w, slope, m, v, i, 0.03 * (1.0 - 0.8 * done))
            best.append((points.mean(), rules))
            if i % 20 == 0:
                print("  lượt {}: mạng {:.3f}, luật mờ {:.3f}".format(i, *np.mean(best[-20:], 0)), flush=True)
        # ---- the exam: 1024 movements it has never seen
        cand = [w] if used is None else [used, w]
        parts = pool.map(test, [(cand, range(2 * 10 ** 6 + c, 2 * 10 ** 6 + 1024, 16)) for c in range(16)])
    kind = np.concatenate([p[0] for p in parts])
    runs = [{k: np.concatenate([r[k] for r in rs], 1) for k in rs[0]}
            for rs in [[p[1] for p in parts]] + [[p[2][c] for p in parts] for c in range(len(cand))]]
    names = ["luật mờ"] + ["mạng đang dùng"] * (used is not None) + ["mạng mới"]
    fast = runs[0]["miss"][0] >= 2.0
    for title, which in (("vật nằm yên", kind == "still"), ("hạ xuống gắp", kind == "grasp"),
                         ("vật chạy chậm", (kind == "moving") & ~fast), ("vật chạy nhanh", (kind == "moving") & fast)):
        print(f"\n{title} ({which.sum()} lần)      cách tâm (cm)   giật mạnh / phút   gia tốc (cm/s²)   ngoài hình (%)")
        for name, r in zip(names, runs):
            print(f"  {name:16s}" + "".join(f"{r[k][0][which].mean():17.2f}" for k in ("miss", "jerks", "rough", "out")))
    points = [float(cost(r, runs[0])[0]) for r in runs]
    print("\nĐiểm: " + ", ".join(f"{n} {p:.3f}" for n, p in zip(names, points)))
    if points[-1] >= min(points[:-1]):
        raise SystemExit("Mạng mới không hơn: giữ nguyên.")
    np.savez(a.out, **{k: x.astype(np.float32) for k, x in split(w).items()})
    print(f"Đã lưu {a.out}. start.sh tự dùng.")


if __name__ == "__main__":
    main()
