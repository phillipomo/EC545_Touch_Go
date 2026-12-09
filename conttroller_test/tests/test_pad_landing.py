#!/usr/bin/env python3
"""Fast offline tests for the pad landing logic in track_pad.py (no hardware, no real time).

    .venv/bin/python conttroller_test/tests/test_pad_landing.py
"""
import math
import random
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
import track_pad as tp  # noqa: E402
from mocap_hold import HoldController  # noqa: E402

RATE = 60.0          # pad samples per second (the script samples at its 50 Hz loop)


def feed(fn, secs=1.3, noise=0.0003, seed=1):
    """fn(t) -> (x, z, heading or None). Returns the monitor's verdict at the end."""
    rng = random.Random(seed)
    mon = tp.PadMonitor()
    n = int(secs * RATE)
    for i in range(n + 1):
        t = i / RATE
        x, z, h = fn(t)
        mon.add(t, [x + rng.gauss(0, noise), 0.30, z + rng.gauss(0, noise)],
                None if h is None else h + rng.gauss(0, 0.1))
    return mon.evaluate(n / RATE)


def test_still_pad_is_safe():
    safe, why, m = feed(lambda t: (0.0, 0.0, 10.0))
    assert safe, why
    assert m["speed"] < 0.01 and m["yaw_rate"] < 1.0


def test_straight_slow_pad_is_safe():
    safe, why, m = feed(lambda t: (0.10 * t, 0.05 * t, 30.0))
    assert safe, why
    assert abs(m["vel"][0] - 0.10) < 0.01 and abs(m["vel"][1] - 0.05) < 0.01


def test_turning_in_place_is_unsafe():
    safe, why, _ = feed(lambda t: (0.0, 0.0, 20.0 * t))
    assert not safe and "turning" in why, why


def test_turning_heading_wraps():
    safe, why, m = feed(lambda t: (0.0, 0.0, 175.0 + 20.0 * t))       # crosses +180 -> -180
    assert not safe and "turning" in why and abs(m["yaw_rate"] - 20) < 2, (why, m)


def test_curving_path_without_heading_is_unsafe():
    def arc(t, w=math.radians(40), v=0.12):
        return v / w * math.sin(w * t), v / w * (1 - math.cos(w * t)), None
    safe, why, _ = feed(arc)
    assert not safe and "bending" in why, why


def test_speeding_up_is_unsafe():
    safe, why, _ = feed(lambda t: (0.5 * 0.2 * t * t, 0.0, 0.0), secs=1.05)
    assert not safe and "speed changing" in why, why


def test_zigzag_is_unsafe():
    safe, why, _ = feed(lambda t: (0.05 * t, 0.05 * math.sin(2 * math.pi * 2 * t), 0.0))
    assert not safe, why


def test_wobble_off_line_is_erratic():
    # slow side-to-side wobble too smooth to trip the acceleration check, but well off a straight line
    safe, why, m = feed(lambda t: (0.04 * t, 0.06 * math.sin(2 * math.pi * 0.5 * t + 1.0), 0.0), noise=0.0)
    assert not safe, (why, m)


def test_too_fast_is_unsafe():
    safe, why, _ = feed(lambda t: (0.4 * t, 0.0, 0.0))
    assert not safe and "too fast" in why, why


def test_stale_and_filling():
    mon = tp.PadMonitor()
    for i in range(30):
        mon.add(i / RATE, [0, 0.3, 0], 0.0)
    assert mon.evaluate(29 / RATE)[1] == "pad history filling"
    assert mon.evaluate(29 / RATE + 0.5)[1] == "pad lost"
    assert tp.PadMonitor().evaluate(0.0)[1] == "pad lost"


def test_duplicate_frames_ignored():
    mon = tp.PadMonitor()
    mon.add(0.00, [0, 0.3, 0], 0.0)
    mon.add(0.002, [0, 0.3, 0], 0.0)         # same mocap frame read twice (timing jitter)
    mon.add(-0.01, [1, 0.3, 0], 0.0)         # older than the last one
    mon.add(0.010, [0, 0.3, 0], 0.0)         # next frame: identical position is fine (still pad)
    assert len(mon.samples) == 2


# ---- mission logic with an ideal drone (sits exactly on its target; lands on the pad top)
PAD_Y, CONTACT = 0.30, 0.035


def run_mission(pad_fn, secs=40.0, contact=CONTACT, dt=0.02, stale=None, cushion=0.0, **kw):
    """pad_fn(t, state) -> (x, z, heading). Returns (mission, list of (t, state, event)).
    cushion: ground effect - the drone can't get closer than this above its resting height."""
    ctl = HoldController()
    home = [0.6, 0.035, 0.0]
    ctl.engage(home, 0.0, 79)
    ctl.target[1] = 0.535
    m = tp.PadMission(ctl, contact=contact, **kw)
    m.start_hold(0.0, home)
    pos, vel = list(home), [0.0, 0.0, 0.0]
    pos[1] = 0.535
    hist = [(0.0, "HOVER", "")]
    prev_pad = None
    t = 0.0
    while t < secs and m.state != "LANDED":
        t += dt
        px, pz, ph = pad_fn(t, m.state)
        pad = [px, PAD_Y, pz]
        lost = stale is not None and stale(t, m.state)
        if not lost:
            m.monitor.add(t, pad, ph)
        m.check_pad(t)
        pvel = [0.0, 0.0, 0.0] if prev_pad is None else [(pad[i] - prev_pad[i]) / dt for i in range(3)]
        prev_pad = pad
        m.update(t, dt, pos, vel, pad, not lost, pvel)
        new = list(ctl.target)
        rest = PAD_Y + CONTACT + cushion
        if math.hypot(new[0] - px, new[2] - pz) < 0.2 and new[1] < rest:
            new[1] = rest                                     # sitting on the pad top
        vel = [(new[i] - pos[i]) / dt for i in range(3)]
        pos = new
        if hist[-1][1] != m.state or m.event:
            hist.append((round(t, 2), m.state, m.event))
    return m, hist


def states(hist):
    out = []
    for _, s, _ in hist:
        if not out or out[-1] != s:
            out.append(s)
    return out


def test_mission_lands_on_still_pad_after_10s():
    m, hist = run_mission(lambda t, s: (0.0, 0.0, 0.0))
    seq = states(hist)
    assert seq == ["HOVER", "TRANSIT", "TRACK", "DESCEND", "COMMIT", "LANDED"], seq
    t_desc = next(t for t, s, _ in hist if s == "DESCEND")
    assert t_desc >= 10.0, t_desc
    assert m.land_err < 0.02 and m.attempts == 1


def test_ground_effect_hover_counts_as_touchdown():
    """Flight 005758: the drone floated 3-6 cm over the pad for 5 s (ground effect) and the old
    3 cm rule never fired -> 'no touchdown' abort. Stalled below TOUCH_DH must KILL."""
    m, hist = run_mission(lambda t, s: (0.0, 0.0, 0.0), cushion=0.05)
    assert m.state == "LANDED", states(hist)
    t_commit = next(t for t, s, _ in hist if s == "COMMIT")
    t_land = next(t for t, s, _ in hist if s == "LANDED")
    assert t_land - t_commit < 2.0, (t_commit, t_land)


def test_mission_lands_on_straight_moving_pad():
    m, hist = run_mission(lambda t, s: (-0.06 * t, 0.02 * t, 45.0))
    assert m.state == "LANDED", states(hist)
    assert m.land_err < 0.03, m.land_err


def test_mission_aborts_when_pad_turns_then_retries():
    turn = {}

    def pad(t, s):
        if s == "DESCEND" and "t0" not in turn:
            turn["t0"] = t                                    # starts turning once the drone descends
        t0 = turn.get("t0")
        yaw = 0.0 if t0 is None else 25.0 * min(max(t - t0, 0.0), 2.0)
        return -0.03 * t, 0.0, yaw
    m, hist = run_mission(pad, secs=60)
    seq = states(hist)
    aborts = [e for _, s, e in hist if s == "ABORT" and e]
    assert "ABORT" in seq and any("turning" in e for e in aborts), (seq, aborts)
    assert m.state == "LANDED" and m.attempts == 2, (seq, m.attempts)
    # the abort happened before the commit height: the drone was still above it
    assert seq.index("ABORT") < seq.index("COMMIT"), seq


def test_mission_commit_is_blind():
    swerve = {}

    def pad(t, s):
        if s == "COMMIT" and "t0" not in swerve:
            swerve["t0"] = t
        t0 = swerve.get("t0")
        x = -0.03 * t
        z = 0.0 if t0 is None else 0.20 * (t - t0)          # sudden sideways swerve once blind
        return x, z, 0.0
    m, hist = run_mission(pad, secs=40, max_attempts=1)
    seq = states(hist)
    # no abort while blind: the first thing after COMMIT is the touchdown verdict
    after = seq[seq.index("COMMIT") + 1]
    events = [e for _, s, e in hist if e]
    assert after == "ABORT" and any("MISSED" in e for e in events), (seq, events)
    assert m.land_err > tp.PAD_RADIUS


def test_no_landing_without_contact_calibration():
    m, hist = run_mission(lambda t, s: (0.0, 0.0, 0.0), secs=20, contact=None)
    assert "DESCEND" not in states(hist) and "calibrated" in m.gate_why, (states(hist), m.gate_why)


def test_pad_lost_during_descent_climbs_up():
    gone = {}

    def stale(t, s):
        if s == "DESCEND" and "t0" not in gone:
            gone["t0"] = t + 1.0                              # lost 1 s into the descent
        return "t0" in gone and t >= gone["t0"]
    m, hist = run_mission(lambda t, s: (0.0, 0.0, 0.0), secs=25, stale=stale)
    ab = [(t, e) for t, s, e in hist if s == "ABORT" and e]
    assert ab and "pad lost" in ab[0][1], hist
    # climbing back (not continuing down to the old landing target)
    assert m.ctl.target[1] > PAD_Y + CONTACT + 0.5, m.ctl.target


def test_manual_land_waits_for_g():
    m, hist = run_mission(lambda t, s: (0.0, 0.0, 0.0), secs=20, auto_land=False)
    assert "DESCEND" not in states(hist) and m.gate_why == "ready: g = land", m.gate_why
    m.land_request = True
    m.attempts = 0
    t = 20.0
    for _ in range(5):
        t += 0.02
        m.monitor.add(t, [0, PAD_Y, 0], 0.0)
        m.check_pad(t)
        m.update(t, 0.02, list(m.ctl.target), [0, 0, 0], [0, PAD_Y, 0], True)
    assert m.state == "DESCEND", m.state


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
