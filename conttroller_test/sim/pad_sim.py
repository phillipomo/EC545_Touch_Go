#!/usr/bin/env python3
"""
Fast (not real-time) simulator for horizontal pad tracking, with the plant fitted to the
real flight logs (2026-12-08/09), used to compare and tune the position controllers.

    .venv/bin/python conttroller_test/sim/pad_sim.py              # compare old vs new controller
    .venv/bin/python conttroller_test/sim/pad_sim.py --calibrate  # disturbance level vs the real flight
    .venv/bin/python conttroller_test/sim/pad_sim.py --tune 300   # random-search + refine the gains

Plant (sysid of track_20261209-000546, taghold_20261208-223642, hold_20261208-214421):
  * sticks leave the laptop every 30 ms (BleLink), act ~0.27 s after being set, then a 0.10 s
    first-order attitude lag, achieved tilt = 0.88 x command, body lean bias ~1 deg per axis,
    tiny drag, heading wandering +/-6 deg (the real yaw hold), plus a coloured random
    acceleration disturbance (air, prop wash, attitude-estimate wander).
  * mocap: captured at 120 Hz, but frames reach the laptop ~31 Hz with irregular gaps
    (10-75 ms) and 5-30 ms latency; the script time-stamps them on arrival (that's what the
    real MocapSubscriber does), plus its 0.1 s velocity smoothing.
Robustness: every score is averaged over plant variants (delay 0.20-0.36 s, gain 0.75-1.05,
lag 0.06-0.16 s) and several random seeds, so the tune doesn't overfit one model.
"""
import argparse
import math
import random
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
import mocap_hold as mh  # noqa: E402
import track_ctl as tc  # noqa: E402

G = 9.81
DT = 0.005
LOOP = 0.023                    # real loop period (logs: 23 ms mean)
BLE = 0.030
ARRIVAL_GAPS = (0.010, 0.012, 0.021, 0.025, 0.031, 0.031, 0.035, 0.045, 0.057, 0.074)

# Nominal = the LIGHT drone (camera removed, 2026-12-09): fitted to track_20261209-001621;
# with these numbers the OLD controller reproduces that flight (mean 16 cm off the pad,
# pitch command sd 2.7 deg, 20 % of the time at the tilt limit; real: 16.7 cm, 2.6 deg, 18 %).
# delay / gain may be (pitch, roll) tuples.
NOMINAL = dict(delay=0.35, tau=0.10, gain=1.55, bias=(-1.4, 1.55), drag=0.1,
               dist_sigma=0.06, dist_tau=0.6, hd_sd=6.0, noise=0.0005, kick=(0.0, 1.0))
VARIANTS = [dict(), dict(delay=0.28, gain=1.3), dict(delay=0.28, gain=1.8), dict(delay=0.42, gain=1.3),
            dict(delay=0.42, gain=1.8), dict(delay=0.35, gain=1.3), dict(delay=0.35, gain=1.8),
            dict(delay=0.28, gain=1.55, tau=0.15), dict(delay=0.42, gain=1.55, tau=0.05),
            dict(delay=(0.38, 0.32), gain=(1.65, 1.45))]
# beyond the identified range: must stay calm (no chatter, no divergence), lower weight;
# includes the heavier camera drone (gain ~1.0) in case weight goes back on
EDGE_VARIANTS = [dict(delay=0.22, gain=2.0), dict(delay=0.50, gain=1.6), dict(delay=0.35, gain=2.2),
                 dict(delay=0.30, gain=1.0), dict(delay=0.45, gain=1.0)]
CHATTER_DEG = 3.0       # tilt rms above this = shaking (penalised)
BUSY_W = 0.03           # cost per deg rms of loop-to-loop tilt command change (jitter)
CHATTER_DEG = 3.0       # tilt rms above this = shaking (penalised)


class Plant:
    def __init__(self, seed=1, **kw):
        p = dict(NOMINAL)
        p.update(kw)
        for k in ("delay", "gain"):
            if not isinstance(p[k], (tuple, list)):
                p[k] = (p[k], p[k])
        self.p = p
        self.rng = random.Random(seed)
        self.t = 0.0
        self.x = self.z = 0.0
        self.vx = self.vz = 0.0
        self.tilt = [0.0, 0.0]               # true (pitch, roll) deg
        self.w = [0.0, 0.0]                  # disturbance accel (world)
        self.hd0 = self.rng.uniform(-180, 180)
        self.hd_off = 0.0
        self.sticks = (0, 0)                 # latest set by the controller (pitch, roll) stick units
        self.queue = ([], [])                # per axis: (arrival time at firmware, stick)
        self.fw_cmd = [0, 0]
        self.t_ble = self.rng.uniform(0, BLE)
        self.caps = []                       # (t_capture, x, z)
        self.t_cap = 0.0
        self.t_arrive = self.rng.uniform(0, 0.03)
        self.frame = None                    # (x, z) shown to the laptop
        self.frame_t = -1.0                  # arrival time
        self.ema_v = [0.0, 0.0]
        self.prev = None

    @property
    def heading(self):
        return mh.wrap180(self.hd0 + self.hd_off)

    def set_sticks(self, pitch, roll):
        self.sticks = (pitch, roll)

    def step(self):
        p, dt = self.p, DT
        self.t += dt
        t = self.t
        # BLE: the latest sticks leave every 30 ms, land ~delay after being set (avg)
        if t >= self.t_ble:
            for i in range(2):              # per axis (pitch, roll) delay
                self.queue[i].append((self.t_ble + p["delay"][i] - BLE / 2, self.sticks[i]))
            self.t_ble += BLE
        for i in range(2):
            q = self.queue[i]
            while q and q[0][0] <= t:
                self.fw_cmd[i] = q.pop(0)[1]
        # attitude
        k = dt / p["tau"]
        for i in range(2):
            self.tilt[i] += (p["gain"][i] * self.fw_cmd[i] / 5.0 + p["bias"][i] - self.tilt[i]) * k
        # heading wander (OU, 4 s)
        self.hd_off += -self.hd_off * dt / 4.0 + p["hd_sd"] * math.sqrt(2 * dt / 4.0) * self.rng.gauss(0, 1)
        # disturbance (OU)
        for i in range(2):
            self.w[i] += (-self.w[i] * dt / p["dist_tau"]
                          + p["dist_sigma"] * math.sqrt(2 * dt / p["dist_tau"]) * self.rng.gauss(0, 1))
        af = G * math.tan(math.radians(self.tilt[0])) + p["kick"][0] * math.exp(-t / p["kick"][1])
        ar = G * math.tan(math.radians(self.tilt[1]))
        ax, az = mh.body_to_world(af, ar, self.heading)
        ax += self.w[0] - p["drag"] * self.vx
        az += self.w[1] - p["drag"] * self.vz
        self.vx += ax * dt
        self.vz += az * dt
        self.x += self.vx * dt
        self.z += self.vz * dt
        # mocap capture 120 Hz
        if t >= self.t_cap:
            self.caps.append((t, self.x + self.rng.gauss(0, p["noise"]), self.z + self.rng.gauss(0, p["noise"])))
            self.t_cap += 1 / 120
            if len(self.caps) > 60:
                del self.caps[:30]
        # arrivals at the laptop
        if t >= self.t_arrive:
            lat = self.rng.uniform(0.005, 0.030)
            c = None
            for cap in reversed(self.caps):
                if cap[0] <= t - lat:
                    c = cap
                    break
            if c is not None:
                if self.prev is not None and t > self.prev[0]:
                    dtm = t - self.prev[0]
                    a = min(1.0, dtm / 0.1)          # MocapSubscriber's velocity smoothing
                    self.ema_v[0] += a * ((c[1] - self.prev[1]) / dtm - self.ema_v[0])
                    self.ema_v[1] += a * ((c[2] - self.prev[2]) / dtm - self.ema_v[1])
                self.prev = (t, c[1], c[2])
                self.frame, self.frame_t = (c[1], c[2]), t
            self.t_arrive += self.rng.choice(ARRIVAL_GAPS)

    def mocap(self):
        """(pos, ema vel, age) as track_pad sees them."""
        x, z = self.frame if self.frame else (self.x, self.z)
        return [x, 1.0, z], [self.ema_v[0], 0.0, self.ema_v[1]], self.t - self.frame_t


def pad_still(t):
    return (0.0, 0.0), (0.0, 0.0), (0.0, 0.0)


def pad_straight(t, v=0.10):
    s = max(0.0, t - 3.0)
    vx = v if t >= 3.0 else 0.0
    return (v * s, 0.0), (vx, 0.0), (0.0, 0.0)


def pad_stopgo(t):
    """creeps 0.12 m/s with smooth starts/stops (0.15 m/s^2) and a gentle 20 deg bend."""
    # speed profile: 0 until 3 s, ramp to 0.12 by 3.8 s, hold to 10 s, ramp down to 0 by 10.8, stop to 14, again
    def speed(tt):
        def ramp(a, b, up=True):
            f = clamp01((tt - a) / (b - a))
            return f if up else 1 - f
        if tt < 3.0:
            return 0.0
        if tt < 10.0:
            return 0.12 * ramp(3.0, 3.8)
        if tt < 14.0:
            return 0.12 * ramp(10.0, 10.8, up=False)
        return 0.12 * ramp(14.0, 14.8)
    # integrate path numerically (cached)
    return _path(t, speed)


def clamp01(v):
    return 0.0 if v < 0 else 1.0 if v > 1 else v


_PATH_CACHE = {}


def _path(t, speed):
    key = id(speed.__code__)
    cache = _PATH_CACHE.setdefault(key, [(0.0, 0.0, 0.0, 0.0)])     # (t, x, z, heading)
    while cache[-1][0] < t + 0.02:
        tt, x, z, h = cache[-1]
        dt = 0.01
        s = speed(tt)
        h2 = h + (math.radians(20) / 6.0 if 16 <= tt < 22 else 0.0) * dt     # gentle bend
        cache.append((tt + dt, x + s * math.cos(h) * dt, z + s * math.sin(h) * dt, h2))
    i = min(int(t / 0.01), len(cache) - 2)
    _, x, z, h = cache[i]
    s = speed(t)
    ds = (speed(t + 0.05) - speed(t - 0.05)) / 0.1
    return (x, z), (s * math.cos(h), s * math.sin(h)), (ds * math.cos(h), ds * math.sin(h))


SCENARIOS = {"still": (pad_still, 30.0), "straight": (pad_straight, 25.0), "stopgo": (pad_stopgo, 28.0)}


def run(ctl_kind, scen="still", seed=1, gains=None, warm=False, plant_kw=None, secs=None, trace=False):
    """Simulate; return metrics dict. ctl_kind: 'old' (HoldController) or 'new' (TrackController)."""
    fn, T = SCENARIOS[scen]
    T = secs or T
    pl = Plant(seed=seed, **(plant_kw or {}))
    (px, pz), _, _ = fn(0.0)
    pl.x, pl.z = px, pz
    hdg = pl.heading
    if ctl_kind == "old":
        ctl = mh.HoldController()
        ctl.engage([px, 1.0, pz], hdg, 79)
    else:
        g = dict(gains or {})
        trim = None
        if isinstance(warm, tuple):
            trim = warm
        elif warm:  # what lean_trim.json would hold: learned on an earlier 30 s flight of this plant
            trim = run("new", "still", seed=seed + 100, gains=gains, plant_kw=plant_kw, secs=30)["learned"]
        ctl = tc.TrackController(trim=trim or (0.0, 0.0), **g)
        ctl.engage([px, 1.0, pz], hdg, 79, now=0.0)
    t_next = 0.0
    errs, early, tilts, tr = [], [], [], []
    busy, prev_cmd = [], None
    sat = 0
    n_loops = 0
    while pl.t < T:
        pl.step()
        if pl.t >= t_next:
            t_next += LOOP
            n_loops += 1
            pos, vel, age = pl.mocap()
            (tx, tz), (tvx, tvz), (tax, taz) = fn(pl.t)
            ctl.target[0], ctl.target[2] = tx, tz
            ctl.target_vel = [tvx, 0.0, tvz]
            if ctl_kind == "old":
                (rol, pit, _yaw, _thr), _ = ctl.update(pos, vel, pl.heading, LOOP)
            else:
                ctl.target_acc = [tax, 0.0, taz]
                (rol, pit, _yaw, _thr), _ = ctl.update(pos, vel, pl.heading, LOOP, now=pl.t, age=age)
            pl.set_sticks(pit, rol)
            tilts.append(math.hypot(rol, pit) / 5.0)
            if prev_cmd is not None and pl.t >= 5.0:
                busy.append(((rol - prev_cmd[0]) ** 2 + (pit - prev_cmd[1]) ** 2) / 25.0)
            prev_cmd = (rol, pit)
            lim = 5.0 if ctl_kind == "old" else ctl.max_tilt
            if max(abs(rol), abs(pit)) / 5.0 >= lim - 1e-6:
                sat += 1
            ex, ez = pl.x - tx, pl.z - tz
            e = math.hypot(ex, ez)
            if pl.t < 4.0:
                early.append(e)
            if pl.t >= 5.0:
                errs.append((ex, ez))
            if trace:
                tr.append((pl.t, ex, ez, pit / 5, rol / 5))
            if e > 1.5:                                     # flew off: failure
                return dict(rms=9.9, mean=9.9, max=9.9, early=9.9, tilt=9.9, sat=1.0, lost=True, trace=tr, busy=9.9,
                            learned=None)
    rms = math.sqrt(sum(a * a + b * b for a, b in errs) / len(errs))
    mean = sum(math.hypot(a, b) for a, b in errs) / len(errs)
    mx = max(math.hypot(a, b) for a, b in errs)
    sdx = math.sqrt(sum(a * a for a, _ in errs) / len(errs) - (sum(a for a, _ in errs) / len(errs)) ** 2)
    tilt_rms = math.sqrt(sum(x * x for x in tilts) / len(tilts))
    # tilt "busyness": rms of command changes (deg per loop) -> penalises chatter
    return dict(rms=rms, mean=mean, max=mx, early=max(early), tilt=tilt_rms, sat=sat / n_loops,
                sdx=sdx, lost=False, trace=tr, busy=math.sqrt(sum(busy) / max(1, len(busy))),
                learned=ctl.learned_trim() if ctl_kind == "new" else None)


def dominant_period(xs, dt):
    m = sum(xs) / len(xs)
    zc = sum(1 for a, b in zip(xs, xs[1:]) if (a - m) * (b - m) < 0)
    return 2 * len(xs) * dt / max(1, zc)


def _job(a):
    gains, sc, s, v, warm = a
    r = run("new", sc, seed=s, gains=gains, plant_kw=v, warm=warm)
    return r["rms"], r["tilt"], r["sat"], r["busy"], r["early"]


_POOL = None


def score(gains, seeds=(1, 2, 3), scens=("still", "stopgo"), variants=VARIANTS, warm=False):
    """Robust cost: mean RMS over variants/seeds/scenarios, + worst case, + tilt use."""
    global _POOL
    if _POOL is None:
        import multiprocessing
        _POOL = multiprocessing.Pool()
    jobs = [(gains, sc, s, v, warm) for v in variants for s in seeds for sc in scens]
    edge = [(gains, "stopgo", s, v, warm) for v in EDGE_VARIANTS for s in seeds[:1]]
    kick = [(gains, "still", s, dict(kick=(-1.0, 1.0)), warm) for s in seeds]
    res = _POOL.map(_job, jobs + edge + kick)
    core, eres, kres = res[:len(jobs)], res[len(jobs):len(jobs) + len(edge)], res[len(jobs) + len(edge):]
    vals = [r[0] for r in core]
    worst = max(vals)
    tilt = sum(r[1] for r in core)
    sat = sum(r[2] for r in core)
    n = len(vals)
    mean = sum(vals) / n
    # edge plants: capped rms (a blow-up counts as 0.5 m) + chatter penalty everywhere
    e_rms = sum(min(r[0], 0.5) for r in eres) / len(eres)
    chatter = sum(max(0.0, r[1] - CHATTER_DEG) for r in res) / len(res)
    busy = sum(min(r[3], 3.0) for r in res) / len(res)
    k_early = sum(min(r[4], 1.0) for r in kres) / len(kres)      # take-off kick: worst error in 4 s
    cost = (mean + 0.3 * worst + 0.002 * tilt / n + 0.05 * sat / n + 0.4 * e_rms + 0.03 * chatter
            + BUSY_W * busy + 0.1 * k_early)
    return cost, mean, worst


PARAMS = {  # name: (low, high, log-scale)
    "kp": (0.4, 12.0, True), "kd": (0.6, 8.0, True), "ki": (0.0, 2.0, False),
    "pred_h": (0.0, 0.45, False), "k_dist": (0.0, 1.0, False),
    "q_acc": (0.02, 10.0, True), "q_dist": (0.001, 1.0, True), "r_pos": (0.001, 0.03, True),
    "delay": (0.20, 0.50, False), "gain": (0.8, 2.0, False), "tau": (0.02, 0.15, False),
}


def tune(n_random=200, seed=7, seeds=(1, 2), refine=120, start=None):
    rng = random.Random(seed)
    base = {k: getattr(tc, "MODEL_" + k.upper() if k in ("delay", "gain", "tau") else k.upper()) for k in PARAMS}
    if start:
        base.update(start)
    best = (score(base, seeds=seeds)[0], base)
    print(f"start {best[0] * 100:.2f}  {fmt(base)}", flush=True)

    def sample(center=None, scale=1.0):
        g = {}
        for k, (lo, hi, lg) in PARAMS.items():
            if center is None:
                v = math.exp(rng.uniform(math.log(lo), math.log(hi))) if lg else rng.uniform(lo, hi)
            else:
                c = center[k]
                if lg:
                    v = c * math.exp(rng.gauss(0, 0.35 * scale))
                else:
                    v = c + rng.gauss(0, 0.15 * scale * (hi - lo))
            g[k] = min(hi, max(lo, v))
        return g
    for i in range(n_random):
        g = sample()
        c = score(g, seeds=seeds)[0]
        if c < best[0]:
            best = (c, g)
            print(f"  rand {i:3d} cost {c * 100:.2f}  {fmt(g)}", flush=True)
    scale = 0.6
    for i in range(refine):                         # (1+1)-ES, 1/5th success rule
        g = sample(best[1], scale)
        c = score(g, seeds=seeds)[0]
        if c < best[0]:
            best = (c, g)
            scale = min(1.5, scale * 1.5)
            print(f"  refine {i:3d} cost {c * 100:.2f} step {scale:.2f}  {fmt(g)}", flush=True)
        else:
            scale = max(0.05, scale * 0.9)
    return best


def fmt(g):
    return " ".join(f"{k}={v:.3g}" for k, v in g.items())


def compare(gains=None, seeds=(1, 2, 3, 4, 5)):
    print(f"{'scenario':<10} {'plant':<22} {'controller':<10} {'rms cm':>7} {'mean cm':>8} {'max cm':>7} "
          f"{'first 4s max':>13} {'tilt rms':>9}")
    rows = []
    for sc in ("still", "straight", "stopgo"):
        for vi, v in enumerate(VARIANTS):
            if vi not in (0, 2, 3):
                continue
            label = "nominal" if not v else " ".join(f"{k}={val}" for k, val in v.items())
            for kind, warm in (("old", False), ("new", False), ("new", True)):
                rs = [run(kind, sc, seed=s, gains=gains, plant_kw=v, warm=warm) for s in seeds]
                m = {k: sum(r[k] for r in rs) / len(rs) for k in ("rms", "mean", "max", "early", "tilt")}
                name = kind + ("+trim" if warm else "")
                print(f"{sc:<10} {label:<22} {name:<10} {m['rms'] * 100:7.1f} {m['mean'] * 100:8.1f} "
                      f"{m['max'] * 100:7.1f} {m['early'] * 100:13.1f} {m['tilt']:9.2f}")
                rows.append((sc, label, name, m))
    return rows


def calibrate():
    """Disturbance level that makes the OLD controller look like the real flight
    (TRACK over a still pad: std x 8.0 / z 5.9 cm, mean |off| 8.7 cm, wander period 2-3 s)."""
    for sig in (0.10, 0.15, 0.20, 0.25, 0.30):
        for tau in (0.4, 0.8, 1.5):
            rs = [run("old", "still", seed=s, plant_kw=dict(dist_sigma=sig, dist_tau=tau), trace=True, secs=40)
                  for s in (1, 2, 3)]
            sd = sum(r["sdx"] for r in rs) / 3
            mean = sum(r["mean"] for r in rs) / 3
            per = sum(dominant_period([x for t, x, *_ in r["trace"] if t > 5], LOOP) for r in rs) / 3
            print(f"sigma {sig:.2f} tau {tau:.1f}: old ctl std x {sd * 100:4.1f} cm  mean|off| {mean * 100:4.1f} cm"
                  f"  period ~{per:.1f} s")
    r = run("old", "still", seed=1, plant_kw=dict(dist_sigma=0.0), trace=True, secs=40)
    print(f"no disturbance: old ctl std x {r['sdx'] * 100:.1f} cm mean {r['mean'] * 100:.1f} cm "
          f"period ~{dominant_period([x for t, x, *_ in r['trace'] if t > 5], LOOP):.1f} s")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--calibrate", action="store_true")
    ap.add_argument("--tune", type=int, default=0, help="random samples (then refine)")
    ap.add_argument("--refine", type=int, default=120)
    ap.add_argument("--start", default="", help="k=v,k=v start point for the tune")
    args = ap.parse_args()
    if args.calibrate:
        calibrate()
        return
    if args.tune:
        start = {kv.split("=")[0]: float(kv.split("=")[1]) for kv in args.start.split(",") if kv}
        c, g = tune(args.tune, refine=args.refine, start=start)
        print(f"\nBEST cost {c * 100:.2f}: {fmt(g)}")
        print("full score (5 seeds, 3 scenarios):", [round(x * 100, 2) for x in
                                                     score(g, seeds=(1, 2, 3, 4, 5), scens=("still", "straight", "stopgo"))])
        compare(g)
        return
    compare()


if __name__ == "__main__":
    main()
