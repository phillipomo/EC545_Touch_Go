#!/usr/bin/env python3
"""Runs track_pad.main() against a simulated drone, mocap and a raised pad on a moving
buggy, with scripted keys. Real time (~2 min). No hardware, no Bluetooth, logs to a temp
folder only; never touches hover_thr.json / pad_contact.json / heading_offset.json / lean_trim.json.

    .venv/bin/python conttroller_test/tests/offline_track_pad.py
"""
import collections
import csv
import io
import math
import sys
import tempfile
import threading
import time
import types
from contextlib import redirect_stdout
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
import mocap_hold as mh  # noqa: E402
import track_ctl as tc  # noqa: E402
import track_pad as tp  # noqa: E402

G = 9.81
HOVER_TRUE = 79.0
FLOOR = 0.035            # drone mocap height sitting on the floor
PAD_Y = 0.30             # pad rigid-body height (its top surface; the drone rests at PAD_Y + FLOOR)
PAD_HALF = 0.20          # pad half-size (m)


TILT_DELAY_N = 70        # 0.35 s at 200 Hz: identified tilt-command delay (sim/pad_sim.py)
THR_DELAY_N = 16         # 0.08 s for throttle
TILT_LAG = 0.10
TILT_GAIN = 1.55       # light drone (camera removed), fitted to track_20261209-001621


class World:
    """Drone physics fitted to the real logs (sim/pad_sim.py: slow tilt response, lean bias,
    drag, heading drift) + a raised pad the drone can sit on and ride."""

    def __init__(self, pad_motion=None, lean_bias=1.55):
        self.lock = threading.Lock()
        self.x, self.h, self.z = 0.6, FLOOR, 0.0
        self.vx = self.vh = self.vz = 0.0
        self.psi = -30.0
        self.roll = self.pitch = 0.0
        self.thr_eff = 0.0
        self.pad = [0.0, PAD_Y, 0.0]
        self.pad_v = [0.0, 0.0]
        self.pad_psi = 0.0
        self.pad_motion = pad_motion or (lambda t, w: (0.0, 0.0, 0.0))   # -> (vx, vz, yaw rate deg/s)
        self.mstate = "WAIT"          # mission state, written by SpyMission
        self.lean_bias = lean_bias
        self.state = 0
        self.land_thr = 0.0
        self.sticks = (0, 0, 0, 0)
        self.delay = collections.deque([(0, 0, 0, 0)] * TILT_DELAY_N)
        self.delay_thr = collections.deque([0] * THR_DELAY_N)
        self.link = None
        self.t0 = time.monotonic()
        self.t = 0.0
        self.running = True
        self.max_tilt = 0.0
        self.on_pad = False

    def floor(self):
        over = abs(self.x - self.pad[0]) < PAD_HALF and abs(self.z - self.pad[2]) < PAD_HALF
        return (PAD_Y + FLOOR if over else FLOOR), over

    def run(self):
        dt = 0.005
        nxt = time.monotonic()
        while self.running:
            with self.lock:
                self.t = t = time.monotonic() - self.t0
                vx_p, vz_p, yr = self.pad_motion(t, self)
                self.pad_v = [vx_p, vz_p]
                self.pad[0] += vx_p * dt
                self.pad[2] += vz_p * dt
                self.pad_psi += yr * dt
                if self.state == 1:
                    cmd = self.sticks
                elif self.state == 2:
                    self.land_thr = max(0.0, self.land_thr - 25 * dt)
                    cmd = (0, 0, 0, self.land_thr)
                    if self.land_thr < 15:
                        self.state = 0
                else:
                    cmd = (0, 0, 0, 0)
                self.delay.append(cmd)
                rc, pc, yc, _ = self.delay.popleft()
                self.delay_thr.append(cmd[3])
                tc = self.delay_thr.popleft()
                self.thr_eff += (tc - self.thr_eff) * dt / 0.08
                fl, over = self.floor()
                airborne = self.h > fl + 0.0001 or (self.thr_eff / HOVER_TRUE) ** 2 > 1
                if airborne:
                    self.roll += (TILT_GAIN * rc / 5 + self.lean_bias - self.roll) * dt / TILT_LAG
                    self.pitch += (TILT_GAIN * pc / 5 - 1.4 - self.pitch) * dt / TILT_LAG
                    ax, az = mh.body_to_world(G * math.tan(math.radians(self.pitch)),
                                              G * math.tan(math.radians(self.roll)), self.psi)
                    self.vx = (self.vx + ax * dt) * (1 - 0.3 * dt)
                    self.vz = (self.vz + az * dt) * (1 - 0.3 * dt)
                    self.vh += G * ((self.thr_eff / HOVER_TRUE) ** 2 - 1) * dt
                    self.x += self.vx * dt
                    self.z += self.vz * dt
                    self.h += self.vh * dt
                    self.psi += (-yc / 100 * 120 + 3.0) * dt
                    fl, over = self.floor()
                    if self.h < fl:
                        self.h, self.vh = fl, 0.0
                        self.vx, self.vz = (vx_p, vz_p) if over else (0.0, 0.0)
                        self.roll = self.pitch = 0.0
                    self.on_pad = False
                else:                                          # resting: ride the pad if on it
                    self.roll = self.pitch = 0.0
                    self.vh = 0.0
                    if over:
                        self.x += vx_p * dt
                        self.z += vz_p * dt
                        self.vx, self.vz = vx_p, vz_p
                        self.psi += yr * dt
                    else:
                        self.vx = self.vz = 0.0
                    self.h = fl
                    self.on_pad = over
                self.max_tilt = max(self.max_tilt, abs(self.roll), abs(self.pitch))
            nxt += dt
            time.sleep(max(0.0, nxt - time.monotonic()))


class FakeLink:
    def __init__(self, world):
        self.w = world
        world.link = self
        self.presses = []

    def start(self):
        pass

    def stop(self):
        pass

    def set_sticks(self, rol=0, pit=0, yaw=0, thr=0):
        with self.w.lock:
            self.w.sticks = (rol, pit, yaw, thr)

    def press(self, b):
        with self.w.lock:
            self.presses.append((round(self.w.t, 2), b))
            if b == 24 and self.w.sticks[3] == 0 and self.w.state == 0:
                self.w.state = 1
            elif b == 72 and self.w.state == 1:
                self.w.state, self.w.land_thr = 2, float(self.w.sticks[3])
            elif b == 136:
                self.w.state = 0

    def snapshot(self):
        with self.w.lock:
            raw = [0] * 18
            raw[13] = self.w.state
            raw[14] = 250
            return {"status": "ok", "rate_hz": 20, "age_s": 0.02, "link": "fake",
                    "state": {"raw": raw, "roll": self.w.roll, "pitch": self.w.pitch, "battery_v": 3.9,
                              "motors": [500] * 4}}


class FakeMocap:
    def __init__(self, world, topics):
        self.w, self.topics = world, topics

    def connect(self):
        pass

    def stop(self):
        pass

    def snapshot(self):
        with self.w.lock:
            w = self.w
            return {self.topics[0]: ([w.x, w.h, w.z], mh.wrap180(w.psi), 0.0, [w.vx, w.vh, w.vz], 120, 0.01),
                    self.topics[1]: (list(w.pad), mh.wrap180(w.pad_psi), 0.0,
                                     [w.pad_v[0], 0.0, w.pad_v[1]], 120, 0.01)}, 0


class FakeKeys:
    def __init__(self, world, script):
        self.w, self.script = world, sorted(script)

    def __enter__(self):
        return self

    def __exit__(self, *a):
        pass

    def get(self):
        if self.script and self.w.t >= self.script[0][0]:
            return self.script.pop(0)[1]
        return None


def scenario(name, argv, script, **world_kw):
    w = World(**world_kw)
    tmp = Path(tempfile.mkdtemp())
    tp.LOG_DIR = tmp
    tp.BleLink = lambda name: FakeLink(w)
    tp.MocapSubscriber = lambda broker, port, topics, client_id="": FakeMocap(w, topics)
    tp.Keys = lambda: FakeKeys(w, script)
    tp.load_pad_contact = lambda: FLOOR                  # calibrated: drone rests FLOOR above the pad body
    tp.save_pad_contact = lambda m: None
    saved = []
    mh.save_hover = saved.append                         # never touch the real hover_thr.json
    mh.load_heading_offset = lambda default=0.0: 0.0     # sim mocap heading IS the nose
    tc.load_lean_trim = lambda: (0.0, 0.0)               # never touch the real lean_trim.json
    tc.save_lean_trim = lambda f, r: saved.append(("lean", round(f, 3), round(r, 3)))

    class SpyMission(tp.PadMission):
        def update(self, *a, **k):
            st = super().update(*a, **k)
            w.mstate = st
            return st
    tp.PadMission = SpyMission
    sys.argv = ["track_pad.py", "--hover-thr", "79", "--radius", "4"] + argv
    real_stdin = sys.stdin
    sys.stdin = types.SimpleNamespace(isatty=lambda: True)
    th = threading.Thread(target=w.run, daemon=True)
    th.start()
    out = io.StringIO()
    try:
        with redirect_stdout(out):
            tp.main()
    finally:
        w.running = False
        sys.stdin = real_stdin
        tp.PadMission = SpyMission.__mro__[1]
    rows = list(csv.DictReader(open(next(tmp.glob("track_*.csv")))))
    modes = []
    for r in rows:
        m = r["state"].split(":")[0]
        if not modes or modes[-1][1] != m or (r["note"] != modes[-1][2] and r["note"].startswith(("LANDING", "COMMIT", "TOUCH"))):
            modes.append((float(r["t"]), m, r["note"]))
    print(f"\n=== {name} ===")
    for t, m, note in modes:
        print(f"  {t:6.2f}s {m:<8} {note}")
    tail = out.getvalue().split("KILL sent, disconnecting.")[-1].strip()
    print("  " + tail.replace("\n", "\n  "))
    print(f"  max tilt {w.max_tilt:.1f} deg | drone on the pad at the end: {w.on_pad} | hover saves {saved}")
    return rows, modes, w


def first_t(modes, state):
    return next((t for t, m, _ in modes if m == state), None)


def main():
    ok = True

    # A: pad parked: take off beside it, track, decide after 10 s, land
    rows, modes, w = scenario("A: parked pad", [], [(0.5, "e"), (1.0, "t"), (26.0, "q")])
    t_air = first_t(modes, "HOVER")
    t_desc = first_t(modes, "DESCEND")
    landed = any(n.startswith("TOUCHDOWN") for _, _, n in modes)
    good = landed and w.on_pad and t_desc is not None and t_desc - t_air >= 10.0 and w.state == 0
    print(f"  airborne {t_air:.1f} s, descent started {t_desc - t_air if t_desc else float('nan'):.1f} s later")
    print("  PASS" if good else "  FAIL")
    ok &= good

    # B: buggy creeping straight at 6 cm/s: land on the moving pad
    rows, modes, w = scenario("B: pad moving straight 6 cm/s", [], [(0.5, "e"), (1.0, "t"), (28.0, "q")],
                              pad_motion=lambda t, w: (-0.06, 0.0, 0.0))
    landed = any(n.startswith("TOUCHDOWN") for _, _, n in modes)
    good = landed and w.on_pad and "ABORT" not in [m for _, m, _ in modes]
    print("  PASS" if good else "  FAIL")
    ok &= good

    # C: buggy turns while the drone descends -> ABORT, climb, retry once straight again, land
    turn = {}

    def turning(t, w):
        if w.mstate == "DESCEND" and "t0" not in turn:
            turn["t0"] = t + 0.8
        t0 = turn.get("t0")
        yr = 25.0 if t0 is not None and t0 <= t < t0 + 2.5 else 0.0
        a = math.radians(w.pad_psi)
        return -0.05 * math.cos(a), 0.05 * math.sin(a), yr
    rows, modes, w = scenario("C: pad turns during the descent", [], [(0.5, "e"), (1.0, "t"), (45.0, "q")],
                              pad_motion=turning)
    seq = [m for _, m, _ in modes]
    abort_notes = [n for _, m, n in modes if m == "ABORT"]
    landed = any(n.startswith("TOUCHDOWN") for _, _, n in modes)
    good = ("ABORT" in seq and seq.index("ABORT") < seq.index("COMMIT")
            and any("unsafe" in n for n in abort_notes) and landed and w.on_pad)
    print("  PASS" if good else "  FAIL")
    ok &= good

    # D: buggy swerves AFTER the commit: the drone is blind, so it can't react -> misses, climbs
    swerve = {}

    def swerving(t, w):
        if w.mstate == "COMMIT" and "t0" not in swerve:
            swerve["t0"] = t
        return -0.04, (0.20 if "t0" in swerve and t < swerve["t0"] + 2.0 else 0.0), 0.0
    rows, modes, w = scenario("D: pad swerves after the commit (blind)", ["--max-attempts", "1"],
                              [(0.5, "e"), (1.0, "t"), (28.0, "q")], pad_motion=swerving)
    seq = [m for _, m, _ in modes]
    missed = any("MISSED" in n for _, _, n in modes)
    good = "COMMIT" in seq and seq[seq.index("COMMIT") + 1] == "ABORT" and missed and w.max_tilt < 15
    print("  PASS" if good else "  FAIL")
    ok &= good

    print("\nALL PASS" if ok else "\nSOME FAILED")
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
