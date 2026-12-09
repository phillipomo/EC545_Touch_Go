#!/usr/bin/env python3
"""
Dry run: camera -> drone -> laptop controller, with the motors OFF. Nothing is ever armed.

    .venv/bin/python tag_nav/tag_dry.py                  # show what the controller would do
    .venv/bin/python tag_nav/tag_dry.py --send-sticks    # also send the sticks (drone echoes them)
    .venv/bin/python tag_nav/tag_dry.py --fake           # no drone/camera: synthetic circle

Carry the drone over the tag by hand. The camera pose comes in exactly as in flight
(UART -> drone -> BLE), runs through the same TagSource + HoldController as tag_hold.py,
and the screen shows, in the drone's own directions, where it is relative to the target and
which way it would tilt / climb / turn. Use it to catch sign and axis mistakes before flying:

  move the drone to its own LEFT     -> roll  + (RIGHT)       wrong: SIGN_X
  move it FORWARD (nose direction)   -> pitch - (BACK)        wrong: SIGN_Y
  lower it below the target height   -> thr above hover       (CLIMB)
  turn it clockwise (from above)     -> yaw   - (turn CCW)    wrong: SIGN_YAW
  tip it ~10 deg, camera over a spot -> position moves < ~2 cm (IMU tilt compensation)
  left/right and fwd/back swapped    -> CAM_YAW_OFFSET_DEG (90)

Drone set-up: BENCH = True and TAG_UART = True in flight_con/config.py; upload config.py,
main.py, radio.py and tag_nav/drone/tagport.py. This script never presses ARM, so the
motors cannot start even with BENCH = False.

Keys:
  up/down  target height +/-10 cm     z  target heading = current heading
  c        target = current position (commands should go to ~0)
  r        target back to the tag centre     i  integrators on/off (default off)
  q        quit

Every run is logged to tag_nav/logs/tagdry_<time>.csv.
"""

import argparse
import csv
import math
import sys
import threading
import time
from pathlib import Path

import _paths  # noqa: F401
import droneServer
import mocap_hold as mh
import tag_config as cfg
from droneServer import BleLink
from fc_control import STATE_NAMES, fc_fields, kill
from hover import Keys
from mocap_hold import clamp
from tag_source import TagSource

LOG_DIR = Path(__file__).with_name("logs")
H_MIN, H_MAX, H_STEP = 0.4, 1.5, 0.10
FIELDS = ["t", "tag_flags", "tag_seq", "tag_age_ms", "tag_x_mm", "tag_y_mm", "tag_z_mm", "tag_yaw_cdeg",
          "tag_q", "fresh", "age_s", "x", "h", "z", "vx", "vh", "vz", "heading",
          "target_x", "target_h", "target_z", "e_fwd", "e_right", "e_h", "e_psi", "roll_deg", "pitch_deg",
          "roll_cmd", "pitch_cmd", "yaw_cmd", "thr_cmd", "integrators",
          "drone_state", "drone_loop_hz", "echo_rol", "echo_pit", "echo_yaw", "echo_thr",
          "drone_roll", "drone_pitch", "bat_v"]


def dry_step(src, ctl, st, now, max_thr=100, integrators=False):
    """One controller tick on the latest camera estimate.
    st: {"engaged": bool, "height": m, "hover": stick}. Returns (sticks, dbg, snap):
    sticks (rol, pit, yaw, thr) are all 0 and dbg is None while there is no fresh tag."""
    snap = src.snapshot(now)
    if snap is None or snap[5] > cfg.TAG_FRESH_S:
        return (0, 0, 0, 0), None, snap
    pos, heading, _tilt, vel, _rate, _age = snap
    if not st["engaged"]:
        ctl.engage((0.0, st["height"], 0.0), heading, st["hover"])
        st["engaged"] = True
    if not integrators:                     # held by hand they would only wind up
        ctl.i_x = ctl.i_z = ctl.i_h = 0.0
    sticks, dbg = ctl.update(pos, vel, heading, mh.LOOP_S, max_thr)
    return sticks, dbg, snap


def _dir(v, pos, neg, deadband=0.02):
    return "centred" if abs(v) < deadband else f"{abs(v):.2f} m {pos if v > 0 else neg}"


def describe(sticks, dbg, hover):
    """Two human-readable lines: where the drone is, and what it would do."""
    rol, pit, yaw, thr = sticks
    # e_right > 0: the target is to the drone's right, i.e. the drone is LEFT of it
    where = (f"drone {_dir(dbg['e_right'], 'LEFT', 'RIGHT')}, {_dir(dbg['e_fwd'], 'BEHIND', 'AHEAD')}"
             f" of target, {_dir(dbg['eh'], 'LOW', 'HIGH')} | heading err {dbg['e_psi']:+.0f} deg")
    sat = " [TILT LIMIT]" if max(abs(dbg["roll_deg"]), abs(dbg["pitch_deg"])) >= mh.MAX_TILT - 1e-6 else ""
    dthr = thr - hover
    what = (f"-> would: roll {dbg['roll_deg']:+.1f} deg ({'RIGHT' if rol > 0 else 'LEFT' if rol < 0 else '-'})"
            f"  pitch {dbg['pitch_deg']:+.1f} deg ({'FWD' if pit > 0 else 'BACK' if pit < 0 else '-'})"
            f"  yaw {yaw:+d} ({'turn CW' if yaw > 0 else 'turn CCW' if yaw < 0 else '-'})"
            f"  thr {thr} ({dthr:+d}: {'CLIMB' if dthr > 0 else 'DESCEND' if dthr < 0 else 'hold'}){sat}")
    return where, what


def fake_camera(src, stop, rate=30.0):
    """Synthetic packets like cam_test_sender: a circle of 0.3 m at 1.0 +/- 0.1 m, turning slowly."""
    seq, t0 = 0, time.monotonic()
    while not stop.is_set():
        t = time.monotonic() - t0
        a = 2 * math.pi * t / 8.0
        x, y = int(300 * math.cos(a)), int(300 * math.sin(a))
        z = int(1000 + 100 * math.sin(2 * math.pi * t / 5.0))
        yaw = int(((t * 10.0 + 180) % 360 - 180) * 100)
        src.on_packet((1, seq & 0xFFFF, 35, cfg.TAG_ID or 0, 120, x, y, z, yaw, 0, 0), time.monotonic())
        seq += 1
        time.sleep(1.0 / rate)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--height", type=float, default=1.0, help="target m above the tag")
    ap.add_argument("--max-thr", type=int, default=100)
    ap.add_argument("--hover-thr", type=int, default=None, help="default: hover_thr.json")
    ap.add_argument("--send-sticks", action="store_true", help="send the computed sticks (never ARM)")
    ap.add_argument("--integrators", action="store_true", help="start with the integrators on")
    ap.add_argument("--fake", action="store_true", help="no drone: synthetic camera packets")
    ap.add_argument("--secs", type=float, default=None, help="stop after this long")
    ap.add_argument("--ble-name", default="pyDrone")
    args = ap.parse_args()

    mh.KD_XY = cfg.KD_XY            # camera-mode damping, as in tag_hold's HOLD_TAG
    hover = args.hover_thr if args.hover_thr is not None else mh.load_hover()
    max_thr = clamp(args.max_thr, 0, 100)
    st = {"engaged": False, "height": clamp(args.height, H_MIN, H_MAX), "hover": hover}
    integrators = args.integrators

    stop = threading.Event()
    link = None
    if args.fake:
        src = TagSource(cfg)
        threading.Thread(target=fake_camera, args=(src, stop), daemon=True).start()
    else:
        droneServer.SEND_PERIOD_S = mh.COMMAND_PERIOD_S
        link = BleLink(args.ble_name)
        src = TagSource(cfg, link=link)
        link.start()
    ctl = mh.HoldController()

    print(f"tag_dry: motors stay OFF (never armed) | target {st['height']:.2f} m over tag {cfg.TAG_ID} | "
          f"hover {hover} | KD_XY {mh.KD_XY} | sticks {'SENT' if args.send_sticks else 'not sent'}"
          + (" | FAKE camera" if args.fake else "\nconnecting..."))
    print(__doc__[__doc__.index("Keys:"):__doc__.index("Every run")].rstrip() + "\n\n\n\n")

    LOG_DIR.mkdir(exist_ok=True)
    log_path = LOG_DIR / time.strftime("tagdry_%Y%m%d-%H%M%S.csv")
    f = open(log_path, "w", newline="")
    log = csv.DictWriter(f, fieldnames=FIELDS)
    log.writeheader()
    fmt = lambda v, n=3: "" if v is None else f"{v:.{n}f}"  # noqa: E731

    t0 = time.monotonic()
    try:
        with Keys() as keys:
            while args.secs is None or time.monotonic() - t0 < args.secs:
                now = time.monotonic()
                k = keys.get()
                snap0 = src.snapshot(now)
                if k == "q":
                    break
                elif k in ("up", "down"):
                    st["height"] = clamp(st["height"] + (H_STEP if k == "up" else -H_STEP), H_MIN, H_MAX)
                    if st["engaged"]:
                        ctl.target[1] = st["height"]
                elif k == "z" and st["engaged"] and snap0:
                    ctl.heading0 = snap0[1]
                elif k == "c" and st["engaged"] and snap0:
                    ctl.target = list(snap0[0])
                    st["height"] = ctl.target[1]
                elif k == "r" and st["engaged"]:
                    st["height"] = clamp(args.height, H_MIN, H_MAX)
                    ctl.target = [0.0, st["height"], 0.0]
                elif k == "i":
                    integrators = not integrators

                sticks, dbg, snap = dry_step(src, ctl, st, now, max_thr, integrators)
                if link is not None:
                    if args.send_sticks:
                        link.set_sticks(rol=sticks[0], pit=sticks[1], yaw=sticks[2], thr=sticks[3])
                    else:
                        link.set_sticks()

                # ---- drone telemetry
                d = link.snapshot() if link is not None else {"state": None, "link": "fake"}
                s = d["state"] or {}
                state, hz, _gyro = fc_fields(d) if link is not None else (None, None, None)
                if link is None:
                    drone_txt = "drone: none (--fake)"
                elif not s:
                    drone_txt = f"drone: {d.get('link')} (no telemetry yet)"
                else:
                    warn = "  !! NOT DISARMED !!" if state not in (0, None) else ""
                    drone_txt = (f"drone: {STATE_NAMES.get(state, '--')} | loop {hz} Hz | sticks echoed "
                                 f"{s.get('rc_roll')} {s.get('rc_pitch')} {s.get('rc_yaw')} {s.get('rc_thr')} | "
                                 f"tilt r{s.get('roll', 0):+.1f} p{s.get('pitch', 0):+.1f} | "
                                 f"bat {s.get('battery_v', 0):.2f} V{warn}")

                # ---- screen (3 lines, redrawn in place)
                stt = src.stats()
                if snap is None:
                    l1, l2 = (f"NO TAG yet | packets {stt['received']} (with tag {stt['valid']}, "
                              f"no tag {stt['no_tag']}, wrong id {stt['wrong_id']}, lost {stt['missed']})"), ""
                elif dbg is None:
                    l1 = f"TAG STALE ({snap[5]:.2f} s old) | packets {stt['received']}, no tag {stt['no_tag']}"
                    l2 = "-> would: nothing (stale tag = coast, then LAND in flight)"
                else:
                    pos, hd, _tilt, _vel, rate, age = snap
                    where, l2 = describe(sticks, dbg, ctl.hover)
                    l1 = (f"TAG {rate:2d} Hz age {age * 1000:3.0f} ms | x {pos[0]:+.2f} z {pos[2]:+.2f} h {pos[1]:.2f} "
                          f"hdg {hd:+.0f} | tgt h {ctl.target[1]:.2f} | I {'on' if integrators else 'off'} | {where}")
                sys.stdout.write("\x1b[3F" + "".join(line + "\x1b[K\n" for line in (l1, l2, drone_txt)))
                sys.stdout.flush()

                # ---- log
                raw = src.raw
                pos, hd, vel = (snap[0], snap[1], snap[3]) if snap else ((None,) * 3, None, (None,) * 3)
                tgt = ctl.target if st["engaged"] else [None] * 3
                dg = dbg or {}
                log.writerow({
                    "t": f"{now - t0:.3f}",
                    "tag_flags": raw[0] if raw else "", "tag_seq": raw[1] if raw else "",
                    "tag_age_ms": raw[2] if raw else "", "tag_x_mm": raw[5] if raw else "",
                    "tag_y_mm": raw[6] if raw else "", "tag_z_mm": raw[7] if raw else "",
                    "tag_yaw_cdeg": raw[8] if raw else "", "tag_q": raw[4] if raw else "",
                    "fresh": int(dbg is not None), "age_s": fmt(snap[5] if snap else None),
                    "x": fmt(pos[0]), "h": fmt(pos[1]), "z": fmt(pos[2]),
                    "vx": fmt(vel[0]), "vh": fmt(vel[1]), "vz": fmt(vel[2]), "heading": fmt(hd, 1),
                    "target_x": fmt(tgt[0]), "target_h": fmt(tgt[1]), "target_z": fmt(tgt[2]),
                    "e_fwd": fmt(dg.get("e_fwd")), "e_right": fmt(dg.get("e_right")), "e_h": fmt(dg.get("eh")),
                    "e_psi": fmt(dg.get("e_psi"), 1), "roll_deg": fmt(dg.get("roll_deg"), 2),
                    "pitch_deg": fmt(dg.get("pitch_deg"), 2),
                    "roll_cmd": sticks[0], "pitch_cmd": sticks[1], "yaw_cmd": sticks[2], "thr_cmd": sticks[3],
                    "integrators": int(integrators),
                    "drone_state": STATE_NAMES.get(state, "") if state is not None else "", "drone_loop_hz": hz or "",
                    "echo_rol": s.get("rc_roll", ""), "echo_pit": s.get("rc_pitch", ""),
                    "echo_yaw": s.get("rc_yaw", ""), "echo_thr": s.get("rc_thr", ""),
                    "drone_roll": s.get("roll", ""), "drone_pitch": s.get("pitch", ""),
                    "bat_v": s.get("battery_v", "")})
                time.sleep(max(0.0, mh.LOOP_S - (time.monotonic() - now)))
    except KeyboardInterrupt:
        pass
    finally:
        stop.set()
        if link is not None:
            kill(link)          # zero sticks + KILL, like every other script
            time.sleep(0.4)
            link.stop()
        f.close()
        stt = src.stats()
        print(f"\ntag packets: {stt['received']} received, {stt['valid']} with the tag, {stt['no_tag']} without, "
              f"{stt['missed']} lost ({stt['missed_pct']:.1f} %), wrong id {stt['wrong_id']}")
        print(f"log: {log_path}")


if __name__ == "__main__":
    main()
