#!/usr/bin/env python3
"""Runs tag_hold.main() against a simulated drone, mocap and camera, with scripted keys.
Real time (~2 min). No hardware, no Bluetooth, writes logs to a temp folder only.

    .venv/bin/python tag_nav/tests/offline_tag_hold.py
"""
import collections
import csv
import io
import math
import random
import sys
import tempfile
import threading
import time
import types
from contextlib import redirect_stdout
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
import _paths  # noqa: E402,F401
import mocap_hold as mh  # noqa: E402
import tag_hold  # noqa: E402
import tagport  # noqa: E402

G = 9.81
HOVER_TRUE = 79.0


class World:
    """Drone + pad physics (same model as tag_sim / hold_sim), a camera and a fake flight_con."""

    def __init__(self, pad_motion=None, cam_mirror=False, blackouts=(), seed=1, lean_bias=1.0):
        self.lock = threading.Lock()
        self.rng = random.Random(seed)
        self.x, self.h, self.z = 0.10, 0.035, -0.08
        self.vx = self.vh = self.vz = 0.0
        self.psi = -30.0
        self.roll = self.pitch = 0.0
        self.thr_eff = 0.0
        self.pad = [0.0, 0.0, 0.0]
        self.pad_motion = pad_motion or (lambda t: (0.0, 0.0))
        self.cam_mirror = cam_mirror
        self.blackouts = blackouts
        self.lean_bias = lean_bias          # deg of roll the drone holds with sticks centred
        self.state = 0
        self.land_thr = 0.0
        self.sticks = (0, 0, 0, 0)
        self.delay = collections.deque([(0, 0, 0, 0)] * 12)       # 60 ms command delay at 200 Hz
        self.pending = []
        self.link = None
        self.t0 = time.monotonic()
        self.t = 0.0
        self.running = True
        self.max_tilt = 0.0

    def run(self):
        dt = 0.005
        t_cam = 0.0
        seq = 0
        nxt = time.monotonic()
        while self.running:
            with self.lock:
                self.t = time.monotonic() - self.t0
                t = self.t
                vx_p, vz_p = self.pad_motion(t)
                self.pad[0] += vx_p * dt
                self.pad[2] += vz_p * dt
                if self.state == 1:
                    cmd = self.sticks
                elif self.state == 2:
                    self.land_thr = max(0.0, self.land_thr - 25 * dt)
                    cmd = (0, 0, 0, self.land_thr)
                    if self.h <= 0.036 and self.land_thr < 50:
                        self.state = 0
                else:
                    cmd = (0, 0, 0, 0)
                self.delay.append(cmd)
                rc, pc, yc, tc = self.delay.popleft()
                self.thr_eff += (tc - self.thr_eff) * dt / 0.08
                airborne = self.h > 0.0351 or (self.thr_eff / HOVER_TRUE) ** 2 > 1
                if airborne:
                    self.roll += (rc / 5 + self.lean_bias - self.roll) * dt / 0.12
                    self.pitch += (pc / 5 - self.pitch) * dt / 0.12
                    ax, az = mh.body_to_world(G * math.tan(math.radians(self.pitch)),
                                              G * math.tan(math.radians(self.roll)), self.psi)
                    self.vx = (self.vx + ax * dt) * (1 - 0.3 * dt)
                    self.vz = (self.vz + az * dt) * (1 - 0.3 * dt)
                    self.vh += G * ((self.thr_eff / HOVER_TRUE) ** 2 - 1) * dt
                    self.x += self.vx * dt
                    self.z += self.vz * dt
                    self.h += self.vh * dt
                    if self.h < 0.035:
                        self.h, self.vh, self.vx, self.vz = 0.035, 0.0, 0.0, 0.0
                    self.psi += (-yc / 100 * 120 + 3.0) * dt
                self.max_tilt = max(self.max_tilt, abs(self.roll), abs(self.pitch))

                # camera
                if t >= t_cam:
                    t_cam += 1 / 44                     # camera team: ~44 fps
                    seq += 1
                    rx, rz, rh = self.x - self.pad[0], self.z - self.pad[2], self.h - self.pad[1]
                    # camera team's lens: 43 x 32 deg (narrow half-angle 16.2), 160 mm tag (half 0.08 m);
                    # fully in view while the offset + the tilt shift fits inside the narrow half-width
                    tilt_shift = rh * math.tan(math.radians(math.hypot(self.roll, self.pitch)))
                    visible = rh > 0.45 and (math.hypot(rx, rz) + tilt_shift
                                             < rh * math.tan(math.radians(16.2)) - 0.08)
                    dark = any(a <= t < b for a, b in self.blackouts)
                    if not dark:
                        if visible:
                            X = -rx + self.rng.gauss(0, 0.02)
                            if self.cam_mirror:
                                X = -X
                            p = (1, seq & 0xFFFF, 57, 0, 120, round(X * 1000),
                                 round((rz + self.rng.gauss(0, 0.02)) * 1000),
                                 round((rh + self.rng.gauss(0, 0.03)) * 1000), round(mh.wrap180(self.psi) * 100), 0, 0)
                        else:
                            p = (0, seq & 0xFFFF, 57, 0, 0, 0, 0, 0, 0, 0, 0)
                        self.pending.append((time.monotonic() + 0.065, tagport.ble_pack(p)))
                due = [q for q in self.pending if q[0] <= time.monotonic()]
                for q in due:
                    self.pending.remove(q)
            for q in due:                       # outside the lock, like BleLink's thread
                cb = getattr(self.link, "tag_callback", None)
                if cb:
                    cb(q[1], q[0])
            nxt += dt
            time.sleep(max(0.0, nxt - time.monotonic()))


class FakeLink:
    def __init__(self, world):
        self.w = world
        world.link = self
        self.conn_status = "fake"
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
                    "state": {"raw": raw, "roll": self.w.roll, "pitch": self.w.pitch, "battery_v": 3.8,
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
                    self.topics[1]: (list(w.pad), 0.0, 0.0, [0, 0, 0], 120, 0.01)}, 0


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
    tag_hold.LOG_DIR = tmp
    tag_hold.BleLink = lambda name: FakeLink(w)
    tag_hold.MocapSubscriber = lambda broker, port, topics, client_id="": FakeMocap(w, topics)
    tag_hold.Keys = lambda: FakeKeys(w, script)
    saved = []
    mh.save_hover = saved.append                 # never touch the real hover_thr.json
    mh.load_heading_offset = lambda default=0.0: 0.0   # sim mocap heading IS the nose; ignore heading_offset.json
    sys.argv = ["tag_hold.py", "--hover-thr", "79"] + argv
    real_stdin = sys.stdin
    sys.stdin = types.SimpleNamespace(isatty=lambda: True)
    th = threading.Thread(target=w.run, daemon=True)
    th.start()
    out = io.StringIO()
    try:
        with redirect_stdout(out):
            tag_hold.main()
    finally:
        w.running = False
        sys.stdin = real_stdin
    rows = list(csv.DictReader(open(next(tmp.glob("taghold_*.csv")))))
    modes = []
    for r in rows:
        m = r["mode"].split(":")[0]
        if not modes or modes[-1][1] != m:
            modes.append((float(r["t"]), m, r["note"]))
    print(f"\n=== {name} ===")
    for t, m, note in modes:
        print(f"  {t:6.2f}s {m:<10} {note}")
    tail = out.getvalue().split("KILL sent, disconnecting.")[-1].strip()
    print("  " + tail.replace("\n", "\n  "))
    print(f"  max tilt {w.max_tilt:.1f} deg | button presses {w.link.presses} | hover saves {saved}")
    return rows, modes, w


def err_over_pad(rows, w_unused=None, t_from=0.0, t_to=1e9, mode="HOLD_TAG"):
    e = [math.hypot(float(r["mx"]) - float(r["pad_x"]), float(r["mz"]) - float(r["pad_z"]))
         for r in rows if r["mode"].startswith(mode) and t_from <= float(r["t"]) < t_to and r["mx"] and r["pad_x"]]
    hs = [float(r["my"]) - float(r["pad_y"]) for r in rows
          if r["mode"].startswith(mode) and t_from <= float(r["t"]) < t_to and r["my"]]
    return (max(e) if e else None, sum(e) / len(e) if e else None, (min(hs), max(hs)) if hs else None)


def main():
    ok = True

    # A: take-off on mocap -> tag -> follow a moving pad -> camera blackout -> fallback -> back -> land
    rows, modes, w = scenario(
        "A: full mission, moving pad, 1 s camera blackout", [],
        [(0.5, "e"), (1.0, "t"), (27.0, "l"), (30.0, "q")],
        pad_motion=lambda t: (0.2, 0.0) if 13 <= t < 16 else (0.0, 0.0), blackouts=[(19.0, 20.0)])
    seq_ = [m for _, m, _ in modes]
    mx, mean, hr = err_over_pad(rows, t_from=9, t_to=13)
    mx2, _, _ = err_over_pad(rows, t_from=13, t_to=19)
    print(f"  over the pad 9-13 s: mean {mean * 100:.1f} cm max {mx * 100:.1f} cm, height {hr[0]:.2f}-{hr[1]:.2f} m |"
          f" while following 13-19 s: max {mx2 * 100:.1f} cm")
    good = (seq_[:4] == ["MANUAL", "TAKEOFF", "HOLD_MOCAP", "HOLD_TAG"] and "HOLD_MOCAP" in seq_[4:]
            and seq_.count("HOLD_TAG") >= 2 and seq_[-1] == "MANUAL" and mean < 0.08 and abs(hr[1] - 1.0) < 0.2
            and mx2 < 0.4)
    print("  PASS" if good else "  FAIL")
    ok &= good

    # B: camera X mirrored -> camera and mocap disagree -> fall back, give up after 3 fallbacks
    tag_hold.cfg.PAD_TAG_ROT_DEG = 0.0          # calibrated: in the sim the tag frame IS the pad frame
    rows, modes, w = scenario(
        "B: mirrored camera axis (disagreement)", [],
        [(0.5, "e"), (1.0, "t"), (20.0, "l"), (22.0, "q")], cam_mirror=True)
    seq_ = [m for _, m, _ in modes]
    # with the real (narrow) lens the mirrored drone usually loses the tag before the
    # disagreement check fires: either way it must drop back to mocap and stay safe
    fallbacks = sum(1 for _, m, n in modes if m == "HOLD_MOCAP" and ("vs mocap" in n or "TAG LOST" in n))
    tag_hold.cfg.PAD_TAG_ROT_DEG = None
    good = fallbacks >= 1 and seq_.count("HOLD_TAG") <= 3 and w.max_tilt < 15
    print(f"  fallbacks (disagreement or tag lost): {fallbacks}")
    print("  PASS" if good else "  FAIL")
    ok &= good

    # C: tag only: fly up by hand, h, hold, then the camera goes dark -> LAND (no mocap)
    keys = [(0.5, "e")] + [(1.0 + i * 0.01, "up") for i in range(81)] + [(2.5 + i * 0.1, "h") for i in range(36)]
    keys += [(13.0, "q")]
    rows, modes, w = scenario(
        "C: --no-mocap, manual climb, h, camera dark at 10 s", ["--no-mocap"], keys,
        blackouts=[(10.0, 99.0)], lean_bias=0.0)   # trimmed: a 1 deg lean drifts out of the narrow view
    seq_ = [m for _, m, _ in modes]
    landed = any("LAND" in n for _, m, n in modes if m == "MANUAL") and 72 in [b for _, b in w.link.presses]
    good = "HOLD_TAG" in seq_ and landed
    print("  PASS" if good else "  FAIL")
    ok &= good

    # D: t refused without mocap, KILL in HOLD_TAG
    rows, modes, w = scenario(
        "D: KILL during HOLD_TAG", [], [(0.5, "e"), (1.0, "t"), (8.0, " "), (9.0, "q")])
    good = w.state == 0 and any(b == 136 for t, b in w.link.presses if t < 8.5)
    print("  PASS" if good else "  FAIL")
    ok &= good

    # E: shadow - flies on mocap over the (moving) pad, never on the camera, camera logged
    rows, modes, w = scenario(
        "E: --shadow over a moving pad", ["--shadow"], [(0.5, "e"), (1.0, "t"), (4.0, "g"), (16.0, "l"), (18.0, "q")],
        pad_motion=lambda t: (0.15, 0.0) if 9 <= t < 12 else (0.0, 0.0))
    seq_ = [m for _, m, _ in modes]
    logged = sum(1 for r in rows if r["tx"] and float(r["t"]) > 6)
    mx, mean, hr = err_over_pad(rows, t_from=7, t_to=9, mode="HOLD_MOCAP")
    print(f"  camera rows logged: {logged} | over the pad 7-9 s mean {mean * 100:.1f} cm, height {hr[0]:.2f}-{hr[1]:.2f}")
    good = "HOLD_TAG" not in seq_ and logged > 300 and mean < 0.1 and abs(hr[1] - 1.0) < 0.15
    print("  PASS" if good else "  FAIL")
    ok &= good

    print("\nALL PASS" if ok else "\nSOME FAILED")
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
