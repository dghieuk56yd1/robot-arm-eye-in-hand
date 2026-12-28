#!/usr/bin/env python3
"""Trains the neural network that guesses where a moving object is going to be (arm_ibvs/predictor.py).

  python3 tools/train_predictor.py          about 5 minutes on a CPU; no robot, camera or graphics card needed

Examples: thousands of made-up hand movements (reaching, waving, sliding, stopping, trembling), seen like through
the real camera: late, 8 to 30 pictures per second, with noise, gaps and a swinging arm. The answers come for free:
where the object really was a moment later. If logs/track_*.csv exist (written while following, key 5 of start.sh),
these real movements are learned as well. It goes on from the network in use (--new: from nothing), and the result is
only saved if it beats both the Kalman filter alone and the network in use."""
import argparse
import glob
import os
import sys
import time
from multiprocessing import Pool
from pathlib import Path

os.environ.setdefault("OMP_NUM_THREADS", "1")       # one core per worker while making the examples
os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")
import numpy as np  # noqa: E402

REPO = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(REPO / "ros2_ws/src/arm_ibvs"))
from arm_ibvs.predictor import AHEAD, LIMIT, Predictor  # noqa: E402
from arm_ibvs.speed import MotionFilter  # noqa: E402

OUT = REPO / "ros2_ws/src/arm_ibvs/config/predictor.npz"
DT, SECONDS = 0.01, 8.0                              # a movement is written down 100 times per second
TAU = np.linspace(0.0, AHEAD, 11)                    # s ahead of the last picture
HAND_ACCEL, NOISE = 0.4, 0.003                       # settings of the Kalman filter, see ibvs.yaml


# ---------------------------------------------------------------- made-up hand movements
def reach(a, b, seconds):
    """From a to b the way a hand does it: speed like a bell (minimum jerk)."""
    u = np.arange(1, max(int(seconds / DT), 3) + 1)[:, None] / max(int(seconds / DT), 3)
    return a + (b - a) * (10 * u ** 3 - 15 * u ** 4 + 6 * u ** 5)


def direction(rng):
    a = rng.uniform(0, 2 * np.pi)
    return np.array([np.cos(a), np.sin(a)])


def hand(rng, n):
    kind, p, out = rng.random(), np.zeros(2), []
    if kind < 0.55:                                  # reaching from place to place, with or without rests
        rests, top = rng.random(), np.exp(rng.uniform(np.log(0.04), np.log(0.45)))
        total = 0
        while total < n:
            if rng.random() < rests:
                out.append(np.repeat(p[None], int(rng.uniform(0.05, 1.5) / DT), 0))
            else:
                way = rng.uniform(0.03, 0.30)
                q = p + way * direction(rng) - 0.3 * p     # not away for ever
                out.append(reach(p, q, 1.875 * np.linalg.norm(q - p) / (top * rng.uniform(0.6, 1.2))))
                p = q
            total += len(out[-1])
        x = np.concatenate(out)[:n]
        if rng.random() < 0.4:                       # flowing: the next movement starts before the last one ends
            w = np.hanning(int(rng.uniform(0.1, 0.4) / DT) | 1)
            x = np.stack([np.convolve(np.pad(c, len(w) // 2, mode="edge"), w / w.sum(), "valid") for c in x.T], 1)
        return x
    t = np.arange(n) * DT
    if kind < 0.80:                                  # waving to and fro or in circles
        f = np.exp(rng.uniform(np.log(0.08), np.log(0.9)))
        size = min(np.exp(rng.uniform(np.log(0.015), np.log(0.13))), 0.45 / (2 * np.pi * f))
        phase = 2 * np.pi * f * t + rng.uniform(0.0, 1.0) * np.sin(2 * np.pi * 0.13 * t + rng.uniform(0, 6))
        a, b = direction(rng), direction(rng) * rng.choice([0.0, 0.3, 1.0])
        x = size * (np.outer(np.sin(phase), a) + np.outer(np.cos(phase + rng.uniform(0, 1)), b))
        stop = int(rng.uniform(0.4, 1.5) * n)        # and sometimes the hand stops
        x[stop:] = x[min(stop, n - 1)]
        return x
    if kind < 0.92:                                  # sliding evenly, with corners
        v, x = np.exp(rng.uniform(np.log(0.03), np.log(0.40))), np.zeros((n, 2))
        i = int(rng.uniform(0.2, 1.0) / DT)
        while i < n:
            k = min(i + int(rng.uniform(0.3, 2.0) / DT), n)
            x[i:k] = direction(rng) * v * rng.choice([0.0, 1.0, 1.0, 1.0])
            i = k
        w = np.hanning(int(rng.uniform(0.08, 0.35) / DT) | 1)
        return np.stack([np.convolve(np.pad(c, len(w) // 2, mode="edge"), w / w.sum(), "valid") for c in x.T], 1).cumsum(0) * DT
    return np.zeros((n, 2))                          # lies still


def slow(x, seconds):
    """x followed with a delay"""
    out, y = np.empty_like(x), x[0].copy()
    for i, v in enumerate(x):
        y += (v - y) * DT / seconds
        out[i] = y
    return out


def seen(rng, x):
    """The same movement as the arm measures it: x + the errors that come from the arm's own movement"""
    n = len(x)
    arm = slow(x, rng.uniform(0.15, 0.5))
    speed = np.gradient(arm, DT, axis=0)
    out = x + rng.uniform(-0.04, 0.04) * speed       # joint angles a little early or late
    if rng.random() < 0.5:                           # play in the gears
        out = out + rng.uniform(0.0, 0.004) * np.tanh(speed / 0.01)
    if rng.random() < 0.5:                           # soft base: the arm swings after every movement
        om, damp = 2 * np.pi * rng.uniform(1.2, 4.0), rng.uniform(0.06, 0.2)
        w, v, axis = arm[0].copy(), np.zeros(2), direction(rng)
        swing = np.empty(n)
        for i in range(n):
            v += DT * (om * om * (arm[i] - w) - 2 * damp * om * v)
            w += DT * v
            swing[i] = (w - arm[i]) @ axis
        out = out - rng.uniform(0.3, 1.0) * np.outer(swing, axis)
    return out


def pictures(rng, x):
    """-> times and measured places of the pictures on which the object was found"""
    fps, lost = rng.uniform(8, 30), rng.choice([0.0, 0.05, 0.3]) * rng.random()
    t = np.cumsum(np.maximum(rng.normal(1.0, 0.12, int(SECONDS * fps)), 0.4) / fps)
    t = t[(t < SECONDS) & (rng.random(len(t)) > lost)]
    if rng.random() < 0.2:                           # out of sight for a moment
        a = rng.uniform(1, SECONDS)
        t = t[(t < a) | (t > a + rng.uniform(0.2, 0.9))]
    s = seen(rng, x)
    p = np.stack([np.interp(t, np.arange(len(x)) * DT, s[:, i]) for i in (0, 1)], 1)
    noise = np.exp(rng.uniform(np.log(0.0004), np.log(0.003)))
    e, drift, axis = rng.normal(0, noise, p.shape), np.zeros(2), direction(rng)
    e += np.outer(rng.normal(0, noise * rng.uniform(0, 2), len(p)), axis)       # worse along the line of sight
    slow_noise = noise * rng.uniform(0, 1.5)
    for i in range(len(p)):                          # a box that is off stays off for a while
        drift = 0.8 * drift + 0.6 * rng.normal(0, slow_noise, 2)
        e[i] += drift
    if rng.random() < 0.3:                           # YOLO marks something else beside it for a few pictures
        for i in np.where(rng.random(len(p)) < rng.uniform(0.0, 0.08))[0]:
            e[i:i + rng.integers(1, 5)] += rng.uniform(0.01, 0.10) * direction(rng)
    return t, p + e


def tremble(rng, n):
    t = np.arange(n)[:, None] * DT
    f, size = rng.uniform(5, 11, 2), rng.uniform(0, 0.0008, 2)
    return size * np.sin(2 * np.pi * f * t + rng.uniform(0, 6, 2))


def lessons(t, p, truth_t, truth):
    """Run the pictures through the real filter. -> pieces (what the network sees, right corrections at TAU, speed)"""
    k, out, x, y, v = MotionFilter(HAND_ACCEL, NOISE), [], [], [], []
    for a, b in zip(t, p):
        if not k.update(a, b):
            continue
        if k.input is None:                          # filter started again
            out.append((x, y, v))
            x, y, v = [], [], []
            continue
        real = np.stack([np.interp(a + TAU, truth_t, truth[:, i], right=np.nan) for i in (0, 1)], 1)
        x.append(k.input)
        y.append(real - np.stack([k.straight(a + tau) for tau in TAU]))
        v.append(k.speed)
    out.append((x, y, v))
    return [(np.array(a, np.float32), np.array(b, np.float32), np.array(c, np.float32)) for a, b, c in out if len(a) >= 8]


def example(seed):
    rng, n = np.random.default_rng(seed), int(SECONDS / DT)
    x = hand(rng, n) + tremble(rng, n)
    return lessons(*pictures(rng, x), np.arange(n) * DT, x)


def real_tracks():
    """Real movements: the smoothed measurements themselves are the answers."""
    out = []
    for name in sorted(glob.glob(str(REPO / "logs/track_*.csv"))):
        if os.path.getsize(name) < 1000:             # a few seconds at most
            continue
        a = np.genfromtxt(name, delimiter=",", usecols=(0, 1, 2, 3), invalid_raise=False)
        a = a[np.isfinite(a).all(axis=1)]            # the last line may be cut off
        if len(a) and np.median(a[:, 3]) > 0.2:      # time stamps of the camera not corrected yet: wrong places as well
            print(f"  bỏ qua {os.path.basename(name)}: timestamp camera bị sai")
            continue
        for part in np.split(a, np.where(np.diff(a[:, 0]) > 0.3)[0] + 1):
            if len(part) < 20:
                continue
            t, p = part[:, 0] - part[0, 0], part[:, 1:3] - part[0, 1:3]
            w = np.exp(-0.5 * ((t[:, None] - t[None]) / 0.05) ** 2)
            out += lessons(t, p, t, w @ p / w.sum(1, keepdims=True))
    return out


# ---------------------------------------------------------------- the network
def make_net(hidden):
    import torch
    from torch import nn

    class Net(nn.Module):
        def __init__(self):
            super().__init__()
            self.gru = nn.GRU(7, hidden, batch_first=True)
            self.l1, self.l2 = nn.Linear(hidden + 1, 32), nn.Linear(32, 2)
            nn.init.zeros_(self.l2.weight)           # untrained = Kalman filter alone
            nn.init.zeros_(self.l2.bias)

        def forward(self, x, tau):                   # x (batch, pictures, 7), tau (number of times) -> (b, p, times, 2)
            h, _ = self.gru(x)
            h = h[:, :, None].expand(-1, -1, len(tau), -1)
            t = (tau / AHEAD)[None, None, :, None].expand(h.shape[0], h.shape[1], -1, 1)
            return LIMIT * torch.tanh(self.l2(torch.tanh(self.l1(torch.cat([h, t], -1)))))
    return Net()


def weights(net):
    g, w = net.gru, lambda x: x.detach().cpu().numpy().astype(np.float32)
    return dict(w_in=w(g.weight_ih_l0), w_h=w(g.weight_hh_l0), b_in=w(g.bias_ih_l0), b_h=w(g.bias_hh_l0),
                w1=w(net.l1.weight), b1=w(net.l1.bias), w2=w(net.l2.weight), b2=w(net.l2.bias))


def load(net, name):
    import torch
    w = np.load(name)
    with torch.no_grad():
        for k, p in (("w_in", net.gru.weight_ih_l0), ("w_h", net.gru.weight_hh_l0), ("b_in", net.gru.bias_ih_l0),
                     ("b_h", net.gru.bias_hh_l0), ("w1", net.l1.weight), ("b1", net.l1.bias), ("w2", net.l2.weight),
                     ("b2", net.l2.bias)):
            p.copy_(torch.from_numpy(w[k]))
    return net


def pad(lessons_):
    n = max(len(x) for x, _, _ in lessons_)
    x, y = np.zeros((len(lessons_), n, 7), np.float32), np.full((len(lessons_), n, len(TAU), 2), np.nan, np.float32)
    v = np.zeros((len(lessons_), n), np.float32)
    for i, (a, b, c) in enumerate(lessons_):
        x[i, :len(a)], y[i, :len(a)], v[i, :len(a)] = a, b, c
    return x, y, v


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--examples", type=int, default=12000)
    ap.add_argument("--minutes", type=float, default=4.0)
    ap.add_argument("--new", action="store_true", help="start from nothing, not from the network in use")
    ap.add_argument("--out", default=str(OUT))
    a = ap.parse_args()
    t0 = time.time()
    with Pool() as pool:
        made = [y for x in pool.imap_unordered(example, range(a.examples), 50) for y in x]
        test = [y for x in pool.imap(example, range(10 ** 6, 10 ** 6 + 1500), 50) for y in x]
    real, made_up = real_tracks(), len(test)
    rng = np.random.default_rng(0)
    if real:                                         # every fifth piece is kept back for the test
        test += real[::5]
        real = [r for i, r in enumerate(real) if i % 5]
        made += [real[i] for i in rng.integers(0, len(real), max(len(real), len(made) // 3))] if real else []
    import torch
    torch.set_num_threads(os.cpu_count() or 1)
    torch.manual_seed(0)
    made.sort(key=lambda m: len(m[0]))               # movements of about the same length together
    batches = [pad(made[i:i + 128]) for i in range(0, len(made), 128)]
    batches = [(torch.from_numpy(x), torch.from_numpy(y)) for x, y, _ in batches]
    print(f"{len(made)} đoạn chuyển động để học ({len(real)} đoạn thật), {len(test)} đoạn để kiểm tra, "
          f"{time.time() - t0:.0f} giây", flush=True)
    net, tau_all = make_net(32), torch.tensor(TAU, dtype=torch.float32)
    used = load(make_net(32), a.out) if os.path.exists(a.out) else None
    rate = 3e-3
    if used and not a.new:
        net, rate = load(net, a.out), 1e-3
    opt = torch.optim.Adam(net.parameters(), rate)
    huber = torch.nn.SmoothL1Loss(beta=0.5, reduction="none")
    t0, epoch, order = time.time(), 0, np.arange(len(batches))
    while (done := (time.time() - t0) / (60 * a.minutes)) < 1.0:
        rng.shuffle(order)
        total = 0.0
        for i in order:
            done = min((time.time() - t0) / (60 * a.minutes), 1.0)
            for g in opt.param_groups:
                g["lr"] = rate * (0.5 + 0.5 * np.cos(np.pi * done)) + 3e-5
            x, y = batches[i]
            turn = rng.uniform(0, 2 * np.pi)         # turn and mirror: no direction is special
            c, s, m = np.cos(turn), np.sin(turn), rng.choice([-1.0, 1.0])
            r = torch.tensor([[c, s], [-s * m, c * m]], dtype=torch.float32)
            x = torch.cat([x[..., 0:2] @ r, x[..., 2:3], x[..., 3:5] @ r, x[..., 5:7] @ r], -1)
            pick = torch.from_numpy(np.sort(rng.choice(len(TAU), 4, replace=False)))
            want = y[:, :, pick] @ r
            ok = ~torch.isnan(want)
            error = huber(100 * net(x, tau_all[pick]), 100 * torch.nan_to_num(want))        # cm
            loss = (error * ok).sum() / ok.sum()
            opt.zero_grad()
            loss.backward()
            torch.nn.utils.clip_grad_norm_(net.parameters(), 1.0)
            opt.step()
            total += loss.item()
        epoch += 1
        if epoch % 10 == 1:
            print(f"  lượt {epoch}, sai số học {total / len(batches):.3f}", flush=True)

    x, y, v = pad(test)
    with torch.no_grad():
        guess = net(torch.from_numpy(x), tau_all).numpy()
        before = used(torch.from_numpy(x), tau_all).numpy() if used else None
    model = Predictor(weights(net))                  # the numpy version must say the same
    for z in x[0, :8]:
        model.see(z)
    assert np.allclose(model(TAU[4]), guess[0, 7, 4], atol=1e-4)
    total = {}
    for kind, part in (("mô phỏng", slice(0, made_up)), ("THẬT", slice(made_up, None))):
        moving = v[part] > 0.05
        if moving.sum() < 50:
            continue
        print(f"\nĐoán sai bao nhiêu mm (trung bình), vật đang chạy, chuyển động {kind} chưa từng học:")
        print("  đoán trước        0,10 s   0,20 s   0,30 s   0,40 s")
        for name, e in (("chỉ Kalman", y), ("mạng đang dùng", y - before if used else None), ("mạng mới", y - guess)):
            if e is not None:
                row = [1000 * np.nanmean(np.linalg.norm(e[part, :, i], axis=-1)[moving]) for i in (2, 4, 6, 8)]
                print(f"  {name:14s}" + "".join(f"{r:9.1f}" for r in row))
                total[name] = total.get(name, 0.0) + sum(row)
    if total.pop("mạng mới") >= min(total.values()):
        raise SystemExit("Mạng mới không hơn: giữ nguyên mạng đang dùng.")
    np.savez(a.out, **weights(net))
    print(f"Đã lưu {a.out}. start.sh tự dùng.")


if __name__ == "__main__":
    main()
