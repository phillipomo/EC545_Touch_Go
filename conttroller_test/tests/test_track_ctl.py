#!/usr/bin/env python3
"""Offline tests for the pad-tracking controller (track_ctl.py) and its simulator.

    .venv/bin/python conttroller_test/tests/test_track_ctl.py
"""
import math
import random
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
sys.path.insert(0, str(HERE.parent / "sim"))
import pad_sim  # noqa: E402
import track_ctl as tc  # noqa: E402
from mocap_hold import body_to_world  # noqa: E402


def test_kf_learns_constant_disturbance():
    """Open loop, a steady push is followed (position/velocity) and partly booked as disturbance."""
    kf = tc.AxisKF()
    kf.reset(0.0)
    rng = random.Random(3)
    a, t, dt = 0.12, 0.0, 0.02
    for _ in range(300):
        t += dt
        kf.predict(dt, 0.0)
        if rng.random() < 0.65:
            kf.update(0.5 * a * t * t + rng.gauss(0, 0.003), 0.0)
    assert abs(kf.x[0] - 0.5 * a * t * t) < 0.01 and abs(kf.x[1] - a * t) < 0.05, kf.x
    assert 0.0 < kf.x[2] <= a + 0.03, kf.x


def test_closed_loop_learns_the_lean():
    """What lean_trim.json gets. The KF expresses the lean in its own model units (accel the
    controller must command, via MODEL_GAIN), so the truth is bias * MODEL_GAIN / true gain;
    the integrator also soaks up a little of it. Must be the right sign and within ~0.35 deg."""
    true_gain = pad_sim.NOMINAL["gain"]
    for seed in (1, 2):
        learned = pad_sim.run("new", "still", seed=seed, secs=30)["learned"]
        f, r = (math.degrees(math.atan(x / 9.81)) for x in learned)
        tf, tr = (b * tc.MODEL_GAIN / true_gain for b in pad_sim.NOMINAL["bias"])
        assert abs(f - tf) < 0.35 and abs(r - tr) < 0.35, (seed, f, r, tf, tr)


def test_learned_lean_is_self_consistent():
    """Preloading last flight's learned lean (not the truth) must already cancel take-off drift."""
    cold = [pad_sim.run("new", "still", seed=s)["early"] for s in (1, 2)]
    warm = [pad_sim.run("new", "still", seed=s, warm=True)["early"] for s in (1, 2)]
    assert max(warm) < 0.6 * min(cold), (cold, warm)


def test_kf_uses_command_model():
    """If the commanded acceleration explains the motion, the disturbance estimate stays ~0."""
    kf = tc.AxisKF()
    kf.reset(0.0)
    u, t, dt = 0.3, 0.0, 0.02
    for _ in range(100):
        t += dt
        kf.predict(dt, u)
        kf.update(0.5 * u * t * t, 0.0)
    assert abs(kf.x[2]) < 0.02, kf.x


def test_measurement_age_is_compensated():
    kf = tc.AxisKF()
    kf.reset(0.0, v=0.2)
    t, dt, age = 0.0, 0.02, 0.03
    for _ in range(100):
        t += dt
        kf.predict(dt, 0.0)
        kf.update(0.2 * (t - age), age)          # frames 30 ms old
    assert abs(kf.x[0] - 0.2 * t) < 0.003 and abs(kf.x[1] - 0.2) < 0.01, kf.x


def test_tilt_limited_and_sticks_are_ints():
    c = tc.TrackController(trim=(0.0, 0.0))
    c.engage([0, 1, 0], 30.0, 79, now=0.0)
    c.target[0] = 3.0                            # huge error
    for i in range(100):
        (r, p, y, thr), dbg = c.update([0, 1, 0], [0, 0, 0], 30.0, 0.02, now=0.02 * (i + 1), age=0.01)
        assert isinstance(r, int) and isinstance(p, int)
        assert abs(r) <= tc.MAX_TILT * 5 + 1 and abs(p) <= tc.MAX_TILT * 5 + 1, (r, p)
        assert abs(c.i_xy[0]) <= tc.I_MAX and abs(c.i_xy[1]) <= tc.I_MAX


def test_pushes_toward_target_in_body_frame():
    for hdg in (0.0, 90.0, -135.0):
        c = tc.TrackController(trim=(0.0, 0.0))
        c.engage([0, 1, 0], hdg, 79, now=0.0)
        fx, fz = body_to_world(0.2, 0.0, hdg)    # target 20 cm straight ahead of the nose
        c.target[0], c.target[2] = fx, fz
        (r, p, _, _), _ = c.update([0, 1, 0], [0, 0, 0], hdg, 0.02, now=0.02, age=0.0)
        assert p > 0 and abs(r) <= 1, (hdg, r, p)


def test_trim_preloads_disturbance():
    c = tc.TrackController(trim=(0.1, -0.05))
    c.engage([0, 1, 0], 90.0, 79, now=0.0)
    dx, dz = body_to_world(0.1, -0.05, 90.0)
    assert abs(c.kf[0].x[2] - dx) < 1e-9 and abs(c.kf[1].x[2] - dz) < 1e-9


def test_learned_trim_needs_time():
    c = tc.TrackController(trim=(0.0, 0.0))
    c.engage([0, 1, 0], 0.0, 79, now=0.0)
    for i in range(100):
        c.update([0, 1, 0], [0, 0, 0], 0.0, 0.02, now=0.02 * (i + 1), age=0.0)
    assert c.learned_trim() is None              # < TRIM_SKIP_S + enough samples


def test_coast_keeps_estimator_running():
    c = tc.TrackController(trim=(0.0, 0.0))
    c.engage([0, 1, 0], 0.0, 79, now=0.0)
    for i in range(20):
        c.coast(0.02 * (i + 1), 0.0)
    assert abs(c.t_last - 0.4) < 1e-9 and math.isfinite(c.kf[0].x[0])


def test_new_controller_beats_old_in_calibrated_sim():
    old = [pad_sim.run("old", "still", seed=s) for s in (1, 2, 3)]
    new = [pad_sim.run("new", "still", seed=s) for s in (1, 2, 3)]
    o = sum(r["rms"] for r in old) / 3
    n = sum(r["rms"] for r in new) / 3
    assert not any(r["lost"] for r in new)
    assert n < 0.75 * o and n < 0.07, (o, n)


def test_new_controller_robust_to_slow_drone():
    """Camera-weight drone: long delay, low tilt gain."""
    slow = dict(delay=0.45, gain=1.0, tau=0.12)
    rs = [pad_sim.run("new", "stopgo", seed=s, plant_kw=slow) for s in (1, 2)]
    assert not any(r["lost"] for r in rs) and max(r["rms"] for r in rs) < 0.10, [r["rms"] for r in rs]


def test_new_controller_robust_to_twitchy_drone():
    """Lighter/fresher-battery drone: short delay, high tilt gain - must not limit-cycle."""
    fast = dict(delay=0.25, gain=2.0, tau=0.06)
    rs = [pad_sim.run("new", "still", seed=s, plant_kw=fast) for s in (1, 2)]
    assert not any(r["lost"] for r in rs) and max(r["rms"] for r in rs) < 0.08, [r["rms"] for r in rs]


def test_trim_cuts_takeoff_drift():
    cold = [pad_sim.run("new", "still", seed=s, warm=False)["early"] for s in (1, 2, 3)]
    warm = [pad_sim.run("new", "still", seed=s, warm=True)["early"] for s in (1, 2, 3)]
    assert sum(warm) < 0.8 * sum(cold), (cold, warm)


if __name__ == "__main__":
    fails = 0
    for name, fn in list(globals().items()):
        if name.startswith("test_") and callable(fn):
            try:
                fn()
                print(f"ok    {name}")
            except Exception as e:  # noqa: BLE001
                fails += 1
                print(f"FAIL  {name}: {type(e).__name__}: {e}")
    print(f"\n{'all passed' if not fails else f'{fails} failed'}")
    sys.exit(1 if fails else 0)
