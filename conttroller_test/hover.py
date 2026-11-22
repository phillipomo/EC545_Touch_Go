#!/usr/bin/env python3
"""
Hover in place: take off, hold heading automatically, and let you trim out drift.

    .venv/bin/python hover.py              # hover 20 s then land
    .venv/bin/python hover.py --time 60

Why not full position hold? The drone's own flight controller already keeps
roll/pitch at the commanded angle using the same IMU, so during a drift the
telemetry still reads ~0°. Sideways drift mostly comes from a small IMU
calibration bias (it "thinks" it's level when it isn't), which no telemetry
field can see. What we CAN do from the laptop:

  * Heading hold (automatic): yaw IS measured, so a P-controller steers the
    nose back to the heading it had when the hover started.
  * Trim (manual, remembered): a small constant roll/pitch command that cancels
    the bias. Nudge it with the arrow keys while hovering until drift stops;
    it is saved to hover_trim.json and applied from take-off next time.
  * Altitude hold (automatic): the drone's barometer ALT reads true height, so a
    P-controller on throttle holds ALT_TARGET, and above ALT_CEILING it lands.
    (On the drone, a throttle stick moves its height target; centred = hold.)

Every flight is logged to logs/hover_<time>.csv (sent sticks vs. telemetry).
Options: --no-yaw (disable heading hold), --no-alt (disable altitude hold).

Keys while flying:
  arrows  trim pitch (up/down = forward/back) and roll (left/right)
  0       reset trim to zero
  l / q   land          space   STOP (motors cut)
  Ctrl+C once = land, twice = STOP
"""

import argparse
import csv
import json
import os
import select
import sys
import termios
import time
import tty
from pathlib import Path

from droneServer import BTN_LAND, BTN_TAKEOFF, BleLink, UdpLink, render_line
from testFlight import (MAX_TILT_DEG, MIN_BATTERY_V, STALE_LAND_S, LinkLost,
                        emergency_stop, wait_for_telemetry)

TRIM_FILE = Path(__file__).with_name("hover_trim.json")
CLIMB_S = 4.0          # take_off() climb before heading is locked
LAND_WAIT_S = 6.0
LOOP_S = 0.05          # 20 Hz, same as the controller

# Heading hold
YAW_KP = 1.5           # stick units per degree of heading error
YAW_DEADBAND = 3.0     # degrees: ignore small errors
YAW_MAX = 25           # max yaw stick command
YAW_SIGN = +1          # flip to -1 if heading hold turns the wrong way
YAW_GIVE_UP = 45.0     # degrees: error this large => disable hold (sign likely wrong)

# Altitude hold (uses telemetry ALT from the drone's barometer)
ALT_TARGET = 1.2       # m, same height as take_off(120) in the drone's main.py
ALT_KP = 40            # throttle units per metre of error (0.5 m high -> -20)
ALT_KI = 15            # throttle units per metre-second (removes steady offset)
ALT_I_MAX = 20         # cap on the integral part (anti-windup)
ALT_DEADBAND = 0.10    # m
ALT_MAX_THR = 30       # max throttle command either way
ALT_CEILING = 1.8      # m: above this, stop correcting and LAND

# Trim
TRIM_STEP = 2
TRIM_MAX = 30

LOG_DIR = Path(__file__).with_name("logs")
LOG_FIELDS = ["t", "phase", "key", "sent_rol", "sent_pit", "sent_yaw", "sent_thr",
              "rc_roll", "rc_pitch", "rc_yaw", "rc_thr", "roll", "pitch", "yaw",
              "alt_m", "bat_v", "telem_age_s", "note"]


def wrap180(a):
    return (a + 180.0) % 360.0 - 180.0


def clamp(v, lo, hi):
    return max(lo, min(hi, v))


def load_trim():
    try:
        t = json.loads(TRIM_FILE.read_text())
        return int(t.get("rol", 0)), int(t.get("pit", 0))
    except (OSError, ValueError):
        return 0, 0


def save_trim(rol, pit):
    TRIM_FILE.write_text(json.dumps({"rol": rol, "pit": pit}) + "\n")


class Keys:
    """Non-blocking single-key reader (arrow keys -> 'up'/'down'/'left'/'right')."""

    def __init__(self):
        self.tty = sys.stdin.isatty()
        self.old = None

    def __enter__(self):
        if self.tty:
            self.old = termios.tcgetattr(sys.stdin)
            tty.setcbreak(sys.stdin.fileno())  # keeps Ctrl+C working
        return self

    def __exit__(self, *exc):
        if self.old:
            termios.tcsetattr(sys.stdin, termios.TCSADRAIN, self.old)

    def get(self):
        if not self.tty or not select.select([sys.stdin], [], [], 0)[0]:
            return None
        ch = os.read(sys.stdin.fileno(), 1).decode(errors="ignore")
        if ch == "\x1b":
            # Arrows arrive as ESC [ A (normal mode) or ESC O A (application
            # mode, used by VS Code's terminal and others) - accept both.
            seq = os.read(sys.stdin.fileno(), 2).decode(errors="ignore")
            return {"A": "up", "B": "down", "C": "right", "D": "left"}.get(seq[-1:]) \
                if seq[:1] in ("[", "O") else None
        return ch.lower()


def preflight(link):
    s = wait_for_telemetry(link)["state"]
    problems = []
    if s["battery_v"] < MIN_BATTERY_V:
        problems.append(f"battery {s['battery_v']:.2f} V < {MIN_BATTERY_V} V")
    if abs(s["roll"]) > MAX_TILT_DEG or abs(s["pitch"]) > MAX_TILT_DEG:
        problems.append(f"not level (roll {s['roll']:.1f}°, pitch {s['pitch']:.1f}°)")
    if problems:
        print("pre-flight check failed: " + "; ".join(problems))
        sys.exit(1)
    print(f"pre-flight OK: battery {s['battery_v']:.2f} V")


class AltitudeHold:
    """PI controller: altitude error -> throttle stick. During the climb it only
    corrects downward (never speeds up take_off's own climb) and doesn't integrate."""

    def __init__(self):
        self.i = 0.0

    def update(self, alt, phase, dt):
        err = ALT_TARGET - alt
        if phase == "hover":
            self.i = clamp(self.i + ALT_KI * err * dt, -ALT_I_MAX, ALT_I_MAX)
        p = 0.0 if abs(err) <= ALT_DEADBAND else ALT_KP * err
        cmd = p + (self.i if phase == "hover" else 0.0)
        if phase == "climb" and cmd > 0:
            return 0
        return int(clamp(cmd, -ALT_MAX_THR, ALT_MAX_THR))


class FlightLog:
    def __init__(self):
        LOG_DIR.mkdir(exist_ok=True)
        self.path = LOG_DIR / time.strftime("hover_%Y%m%d-%H%M%S.csv")
        self.f = open(self.path, "w", newline="")
        self.w = csv.DictWriter(self.f, fieldnames=LOG_FIELDS)
        self.w.writeheader()
        self.t0 = time.monotonic()

    def row(self, snap, phase, sent=(0, 0, 0, 0), key="", note=""):
        s = snap["state"] or {}
        r = {"t": f"{time.monotonic() - self.t0:.3f}", "phase": phase, "key": key,
             "sent_rol": sent[0], "sent_pit": sent[1], "sent_yaw": sent[2], "sent_thr": sent[3],
             "alt_m": s.get("altitude_m"), "bat_v": s.get("battery_v"),
             "telem_age_s": f"{snap['age_s']:.3f}" if snap["age_s"] is not None else "",
             "note": note}
        for f in ("rc_roll", "rc_pitch", "rc_yaw", "rc_thr", "roll", "pitch", "yaw"):
            r[f] = s.get(f)
        self.w.writerow(r)

    def close(self):
        self.f.close()


def hover(link, seconds, yaw_enabled=True, alt_enabled=True):
    trim_r, trim_p = load_trim()
    preflight(link)
    print(f"trim from {TRIM_FILE.name}: roll {trim_r:+d}, pitch {trim_p:+d}")
    print(f"plan: take off (120 cm) -> climb {CLIMB_S:g}s -> hover {seconds:g}s -> land")
    print(f"heading hold {'ON' if yaw_enabled else 'OFF'}, altitude hold "
          + (f"ON (target {ALT_TARGET} m, land above {ALT_CEILING} m)" if alt_enabled else "OFF"))
    print(__doc__[__doc__.index("Keys while flying"):].rstrip())
    if not sys.stdin.isatty():
        print("WARNING: no interactive terminal - arrow-key trim is DISABLED. "
              "Run this from a terminal window, not a Run/Debug button or a pipe.")
    if input("type 'fly' to take off: ").strip().lower() != "fly":
        print("aborted.")
        return

    log = FlightLog()
    print(f"logging to {log.path.relative_to(Path(__file__).parent)}")
    last_key = "--"
    yaw_target = None
    yaw_hold = yaw_enabled
    alt_hold = AltitudeHold()
    last_t = time.monotonic()
    note = ""
    t0 = time.monotonic()
    end = CLIMB_S + seconds
    try:
        with Keys() as keys:
            link.set_sticks(trim_r, trim_p, 0, 0)
            link.press(BTN_TAKEOFF)
            log.row(link.snapshot(), "takeoff", (trim_r, trim_p, 0, 0), note="TAKEOFF sent")
            while (el := time.monotonic() - t0) < end:
                snap = link.snapshot()
                if snap["age_s"] is not None and snap["age_s"] > STALE_LAND_S:
                    raise LinkLost(f"no telemetry for {snap['age_s']:.1f}s")
                s = snap["state"]

                # --- keyboard trim / commands
                k = keys.get()
                if k:
                    last_key = {" ": "space"}.get(k, k)
                if k == "up":
                    trim_p += TRIM_STEP
                elif k == "down":
                    trim_p -= TRIM_STEP
                elif k == "right":
                    trim_r += TRIM_STEP
                elif k == "left":
                    trim_r -= TRIM_STEP
                elif k == "0":
                    trim_r = trim_p = 0
                elif k in ("l", "q"):
                    note = "land requested"
                    break
                elif k == " ":
                    log.row(snap, "stop", key="space", note="STOP (spacebar)")
                    emergency_stop(link)
                    return
                trim_r = clamp(trim_r, -TRIM_MAX, TRIM_MAX)
                trim_p = clamp(trim_p, -TRIM_MAX, TRIM_MAX)

                # --- heading hold (after climb)
                yaw_cmd, err = 0, 0.0
                phase = "climb" if el < CLIMB_S else "hover"
                if phase == "hover" and yaw_hold:
                    if yaw_target is None:
                        yaw_target = s["yaw"]
                    err = wrap180(yaw_target - s["yaw"])
                    if abs(err) > YAW_GIVE_UP:
                        yaw_hold = False
                        note = (f"heading hold OFF: error {err:+.0f}° - "
                                "if it turned away, set YAW_SIGN = -1")
                    elif abs(err) > YAW_DEADBAND:
                        yaw_cmd = int(clamp(YAW_SIGN * YAW_KP * err, -YAW_MAX, YAW_MAX))

                # --- altitude hold / ceiling guard
                alt = s["altitude_m"]
                if alt > ALT_CEILING:
                    note = f"ALT {alt:.2f} m above ceiling {ALT_CEILING} m"
                    log.row(snap, phase, (trim_r, trim_p, yaw_cmd, 0), note=note)
                    break
                now = time.monotonic()
                thr_cmd = alt_hold.update(alt, phase, now - last_t) if alt_enabled else 0
                last_t = now

                sent = (trim_r, trim_p, yaw_cmd, thr_cmd)
                link.set_sticks(*sent)
                log.row(snap, phase, sent, key=k or "")

                hold_txt = (f"hdg err {err:+5.1f}° y{yaw_cmd:+3d}"
                            if yaw_target is not None and yaw_hold else "hdg --")
                sys.stdout.write(
                    f"\r[{phase} {el:4.1f}s] key {last_key:<5} trim r{trim_r:+d} p{trim_p:+d} | {hold_txt}"
                    f" t{thr_cmd:+3d} | " + render_line(snap) + (f"  << {note}" if note else "") + "\x1b[K")
                sys.stdout.flush()
                time.sleep(LOOP_S)

        print(f"\n{note or 'hover complete'}: landing")
        link.set_sticks()
        link.press(BTN_LAND)
        log.row(link.snapshot(), "landing", note="LAND sent")
        wait(link, LAND_WAIT_S, log)
    except (KeyboardInterrupt, LinkLost) as e:
        why = str(e) if isinstance(e, LinkLost) else "Ctrl+C"
        print(f"\n-- {why}: LANDING (Ctrl+C again to cut motors)")
        link.set_sticks()
        link.press(BTN_LAND)
        log.row(link.snapshot(), "landing", note=f"LAND sent ({why})")
        try:
            wait(link, LAND_WAIT_S, log)
        except KeyboardInterrupt:
            log.row(link.snapshot(), "stop", note="STOP (Ctrl+C x2)")
            emergency_stop(link)
    except Exception as e:
        log.row(link.snapshot(), "stop", note=f"STOP (error: {e})")
        emergency_stop(link)
        raise
    finally:
        log.close()
        save_trim(trim_r, trim_p)
        print(f"\ntrim saved to {TRIM_FILE.name}: roll {trim_r:+d}, pitch {trim_p:+d}")
        print(f"flight log: {log.path}")


def wait(link, seconds, log=None):
    t0 = time.monotonic()
    while time.monotonic() - t0 < seconds:
        snap = link.snapshot()
        if log:
            log.row(snap, "landing")
        sys.stdout.write("\r[landing] " + render_line(snap) + "\x1b[K")
        sys.stdout.flush()
        time.sleep(0.1)


def main():
    ap = argparse.ArgumentParser(description="pyDrone hover with heading hold + trim")
    ap.add_argument("--time", type=float, default=20.0, help="hover seconds after climb")
    ap.add_argument("--no-yaw", action="store_true", help="disable heading hold")
    ap.add_argument("--no-alt", action="store_true", help="disable altitude hold (ceiling guard stays on)")
    ap.add_argument("--wifi", action="store_true")
    ap.add_argument("--ble-name", default="pyDrone")
    ap.add_argument("--drone-ip", default="192.168.4.1")
    ap.add_argument("--port", type=int, default=2390)
    ap.add_argument("--local-port", type=int, default=2390)
    args = ap.parse_args()

    link = (UdpLink(args.drone_ip, args.port, args.local_port) if args.wifi
            else BleLink(args.ble_name))
    link.start()
    try:
        hover(link, args.time, yaw_enabled=not args.no_yaw, alt_enabled=not args.no_alt)
    except KeyboardInterrupt:
        print("\ninterrupted.")
    finally:
        link.set_sticks()
        time.sleep(0.5)
        link.stop()
        time.sleep(0.3)


if __name__ == "__main__":
    main()
