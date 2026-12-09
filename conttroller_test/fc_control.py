#!/usr/bin/env python3
"""
Keyboard control for the flight_con firmware (our own flight controller).

    .venv/bin/python conttroller_test/fc_control.py --max-thr 95
    .venv/bin/python conttroller_test/fc_control.py --max-thr 95 --nudge 15   # gentler steering

With flight_con the throttle stick is ABSOLUTE motor power: stick 0..100 ->
0..100 % x THR_LIMIT on the drone (1.0; was 0.85). With the camera payload hover is around THR 80.
Below stick ~18 the motors only idle and the stabiliser is off.

Steering: each tap tilts the drone briefly (NUDGE stick = NUDGE/100 x 20 deg,
default 25 -> 5 deg) for NUDGE_S seconds, then it returns to level. Holding a
key keeps it tilted (key repeat). Tilt moves the drone that way, then it keeps
coasting - tap the opposite key to stop it.

Keys:
  e          ARM (only accepted with throttle 0, drone level, BENCH off on the drone)
  up / down  throttle +/- THR_STEP          0   throttle to 0
  w / s      tilt forward / back            a / d   tilt left / right
  l          LAND (drone ramps throttle down, then disarms)
  space      KILL - motors off immediately  (also Ctrl+C, and on exit)
  q          kill and quit

Every run is logged to conttroller_test/logs/fc_<time>.csv.
"""

import argparse
import csv
import sys
import time
from pathlib import Path

from droneServer import BTN_LAND, BTN_STOP, BTN_TAKEOFF, BleLink, render_line
from hover import Keys

BTN_ARM, BTN_KILL = BTN_TAKEOFF, BTN_STOP      # flight_con: Y = arm, X = kill
STATE_NAMES = {0: "DISARMED", 1: "ARMED", 2: "LANDING"}
THR_STEP = 1           # finer steps near hover (1 = 1 % motor power)
NUDGE_S = 0.6           # pulse length; > the ~0.5 s key-repeat delay, so holding a key is smooth
MAX_ANGLE_DEG = 20.0    # flight_con config.MAX_ANGLE (full stick), for the display only
STEER = {"w": ("pit", +1), "s": ("pit", -1), "d": ("rol", +1), "a": ("rol", -1)}
LOG_DIR = Path(__file__).with_name("logs")
FIELDS = ["t", "key", "thr_cmd", "roll_cmd", "pitch_cmd", "state", "roll", "pitch", "yaw",
          "m1", "m2", "m3", "m4", "bat_v", "loop_hz", "telem_age_s",
          "gyro_roll", "gyro_pitch", "gyro_yaw"]


def kill(link, times=3):
    link.set_sticks()
    for _ in range(times):
        link.press(BTN_KILL)
        time.sleep(0.12)


def fc_fields(snap):
    """state and loop Hz (fields 13, 14) and gyro rates in deg/s (fields 15-17)
    from the extended flight_con telemetry."""
    raw = (snap["state"] or {}).get("raw", [])
    state = raw[13] if len(raw) > 13 else None
    hz = raw[14] if len(raw) > 14 else None
    gyro = [v / 10 for v in raw[15:18]] if len(raw) > 17 else [None, None, None]
    return state, hz, gyro


def main():
    ap = argparse.ArgumentParser(description="Keyboard control for flight_con")
    ap.add_argument("--max-thr", type=int, default=50, help="throttle stick cap (0..100)")
    ap.add_argument("--nudge", type=int, default=25, help="steering stick per tap (25 = 5 deg)")
    ap.add_argument("--ble-name", default="pyDrone")
    args = ap.parse_args()
    max_thr = max(0, min(100, args.max_thr))
    nudge = max(0, min(100, args.nudge))

    if not sys.stdin.isatty():
        print("Run this from a terminal window (keys are needed).")
        sys.exit(1)

    link = BleLink(args.ble_name)
    link.start()
    print(__doc__[__doc__.index("Keys:"):__doc__.index("Every run")].rstrip())
    print(f"throttle cap: {max_thr} (step {THR_STEP}) | steering: {nudge} = "
          f"{nudge / 100 * MAX_ANGLE_DEG:.0f} deg for {NUDGE_S} s per tap\nconnecting...")

    LOG_DIR.mkdir(exist_ok=True)
    log_path = LOG_DIR / time.strftime("fc_%Y%m%d-%H%M%S.csv")
    f = open(log_path, "w", newline="")
    log = csv.DictWriter(f, fieldnames=FIELDS)
    log.writeheader()

    thr = 0
    steer = {"pit": [0, 0.0], "rol": [0, 0.0]}   # axis -> [stick value, active until]
    note = ""
    t0 = time.monotonic()
    quit_ = False
    try:
        with Keys() as keys:
            while not quit_:
                snap = link.snapshot()
                state, hz, gyro = fc_fields(snap)
                now = time.monotonic()
                pressed = []
                while (k := keys.get()) is not None:      # handle every pending key
                    pressed.append(k)
                    if k == "up":
                        thr = min(max_thr, thr + THR_STEP)
                    elif k == "down":
                        thr = max(0, thr - THR_STEP)
                    elif k == "0":
                        thr = 0
                    elif k in STEER:
                        axis, sign = STEER[k]
                        steer[axis] = [sign * nudge, now + NUDGE_S]
                    elif k == "e":
                        thr = 0
                        link.set_sticks(thr=0)
                        time.sleep(0.1)          # make sure the drone sees throttle 0 first
                        link.press(BTN_ARM)
                        note = "ARM sent (refused if BENCH on / not level / throttle > 0)"
                    elif k in ("l", " "):
                        if k == "l":
                            link.press(BTN_LAND)
                            note = "LAND sent"
                        else:
                            kill(link)
                            note = "KILL sent"
                        # zero everything and drop any keys typed in the same instant,
                        # so nothing is sent on top of a land/kill
                        thr = 0
                        steer = {"pit": [0, 0.0], "rol": [0, 0.0]}
                        while (k2 := keys.get()) is not None:   # discard, but never lose a quit
                            if k2 == "q":
                                quit_ = True
                        state = 0 if k == " " else 2
                        break
                    elif k == "q":
                        quit_ = True
                        break

                for axis in steer:                       # expire finished nudges
                    if now >= steer[axis][1]:
                        steer[axis][0] = 0
                rol_cmd, pit_cmd = steer["rol"][0], steer["pit"][0]

                # Throttle and steering only while the drone itself reports ARMED.
                # Disarmed / LANDING / no telemetry -> 0, so nothing can jump later.
                if state != 1:
                    if any(k == "up" or k in STEER for k in pressed):
                        note = "not armed - press e to arm first"
                    thr = rol_cmd = pit_cmd = 0
                    steer = {"pit": [0, 0.0], "rol": [0, 0.0]}
                link.set_sticks(rol=rol_cmd, pit=pit_cmd, thr=thr)

                s = snap["state"] or {}
                st = STATE_NAMES.get(state, "--")
                motors = s.get("motors") or [None] * 4
                log.writerow({"t": f"{now - t0:.3f}", "key": " ".join(pressed), "thr_cmd": thr,
                              "roll_cmd": rol_cmd, "pitch_cmd": pit_cmd,
                              "state": st, "roll": s.get("roll"), "pitch": s.get("pitch"),
                              "yaw": s.get("yaw"), "m1": motors[0], "m2": motors[1],
                              "m3": motors[2], "m4": motors[3], "bat_v": s.get("battery_v"),
                              "loop_hz": hz,
                              "telem_age_s": f"{snap['age_s']:.3f}" if snap["age_s"] else "",
                              "gyro_roll": gyro[0], "gyro_pitch": gyro[1], "gyro_yaw": gyro[2]})
                steer_txt = ("".join(c for c, on in (("F", pit_cmd > 0), ("B", pit_cmd < 0),
                                                     ("L", rol_cmd < 0), ("R", rol_cmd > 0)) if on)
                             or "-")
                sys.stdout.write(f"\r[{st:<8}] THR {thr:3d}/{max_thr} steer {steer_txt:<2} | "
                                 + render_line(snap) + (f" | loop {hz}Hz" if hz else "")
                                 + (f"  << {note}" if note else "") + "\x1b[K")
                sys.stdout.flush()
                time.sleep(0.05)
    except KeyboardInterrupt:
        pass
    finally:
        kill(link)
        print("\nKILL sent, disconnecting.")
        time.sleep(0.4)
        link.stop()
        f.close()
        print(f"log: {log_path}")


if __name__ == "__main__":
    main()
