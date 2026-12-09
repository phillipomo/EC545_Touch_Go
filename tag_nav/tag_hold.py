#!/usr/bin/env python3
"""
Hover over the landing-pad AprilTag using the drone's own camera (stage 5 of tag_nav).

    .venv/bin/python tag_nav/tag_hold.py                 # mocap take-off + mocap safety net
    .venv/bin/python tag_nav/tag_hold.py --no-mocap      # tag only (fly up by hand, then h)
    .venv/bin/python tag_nav/tag_hold.py --shadow        # stage 3: fly on mocap only, log the camera

With mocap (default): arm (e), press t. The drone takes off on mocap exactly like
mocap_hold.py and holds 1.0 m up (HOLD_MOCAP). Start next to the pad: the camera sees
about +/-0.2 m around itself at 1.0 m, so the tag is in view and there is no search. As soon as the
camera has seen the tag steadily for --switch-after s it switches to HOLD_TAG: positions now come from the
camera, relative to the tag, and the target glides to --height above the tag centre.
If the pad moves, the drone follows (the tag IS the origin).
Mocap stays on as a safety net: if the camera loses the tag, or camera and mocap disagree
about where the drone is relative to the pad, it drops back to HOLD_MOCAP where it is.

Keys - MANUAL:
  e          ARM                      up/down  throttle +/-1     0  throttle to 0
  t          AUTO TAKE-OFF (mocap) -> HOLD_MOCAP -> HOLD_TAG
  w/s a/d    tilt nudge (as fc_control)
  h          HOLD_TAG now (armed, airborne, tag in view)
Keys - TAKE-OFF:
  any key    abort (throttle 0)        space  KILL
Keys - HOLD_MOCAP / HOLD_TAG:
  up/down    height above the tag +/-10 cm
  g          switch to HOLD_TAG now (tag in view)       b  back to HOLD_MOCAP
  m          back to MANUAL (throttle set to the hover estimate)
Always:
  l          LAND        space  KILL        q  kill and quit

Every run is logged to tag_nav/logs/taghold_<time>.csv (tag, mocap and commands).
"""

import argparse
import csv
import math
import sys
import time
from pathlib import Path

import _paths  # noqa: F401
import droneServer
import mocap_hold as mh
import tag_config as cfg
from droneServer import BTN_LAND, BleLink
from drone_mocap_viewer import DEFAULT_BROKER, DEFAULT_PORT, DEFAULT_TOPIC, MocapSubscriber
from fc_control import BTN_ARM, NUDGE_S, STATE_NAMES, STEER, THR_STEP, fc_fields, kill
from hover import Keys
from mocap_hold import body_to_world, clamp, world_to_body
from tag_source import TagSource, glide, pad_frame, tag_in_pad

LOG_DIR = Path(__file__).with_name("logs")
PAD_TOPIC = "rb/landing_pad"
GOAL_H_MIN, GOAL_H_MAX = 0.4, 1.5
HEIGHT_STEP = 0.10
DISAGREE_M = 0.30           # camera vs mocap (drone relative to pad) -> back to HOLD_MOCAP
DISAGREE_S = 0.3            # ...for this long (one bad frame is not enough)
TAKEOFF_H = 1.0             # m: camera 43 x 32 deg; at 1.0 m the 160 mm tag stays fully in view within
                            # ~0.2 m of the lens axis (~12 cm with 5 deg of tilt): take off next to the pad

FIELDS = ["t", "mode", "keys", "state", "tag_flags", "tag_seq", "tag_age_ms", "tag_x_mm", "tag_y_mm",
          "tag_z_mm", "tag_yaw_cdeg", "tag_q", "tag_age_s", "tx", "th", "tz", "tvx", "tvh", "tvz",
          "t_heading", "mocap_age", "mx", "my", "mz", "m_heading", "pad_x", "pad_y", "pad_z", "pad_heading",
          "dist_tag", "dist_mocap", "dh_tag", "dh_mocap", "gap_xy", "target_x", "target_h", "target_z",
          "e_fwd", "e_right", "e_h", "e_psi", "roll_cmd", "pitch_cmd", "yaw_cmd", "thr_cmd",
          "roll", "pitch", "m1", "m2", "m3", "m4", "bat_v", "note"]


def carry_integrators(ctl, heading_from, heading_to):
    """Re-express the horizontal integrators (lean trim the controller has learned) when the
    position frame changes: room frame -> drone body frame -> new frame."""
    i_f, i_r = world_to_body(ctl.i_x, ctl.i_z, heading_from)
    return body_to_world(i_f, i_r, heading_to)


def main():
    ap = argparse.ArgumentParser(description="Hover over the AprilTag with the drone camera")
    ap.add_argument("--height", type=float, default=1.0,
                    help="m above the tag (camera team: below ~0.45 m the tag barely fits; at 0.6 m it leaves\n"
                         "the picture after ~4 cm of drift with 5 deg tilt, at 1.0 m after ~12 cm)")
    ap.add_argument("--max-thr", type=int, default=95)
    ap.add_argument("--nudge", type=int, default=25)
    ap.add_argument("--no-mocap", action="store_true", help="tag only: no mocap take-off, no safety net")
    ap.add_argument("--broker", default=DEFAULT_BROKER)
    ap.add_argument("--mqtt-port", type=int, default=DEFAULT_PORT)
    ap.add_argument("--topic", default=DEFAULT_TOPIC)
    ap.add_argument("--pad-topic", default=PAD_TOPIC)
    ap.add_argument("--client-id", default="drone545_taghold")
    ap.add_argument("--ble-name", default="pyDrone")
    ap.add_argument("--hover-thr", type=int, default=None)
    ap.add_argument("--takeoff-height", type=float, default=TAKEOFF_H, help="m above the floor")
    ap.add_argument("--burst", type=int, default=mh.BURST)
    ap.add_argument("--shadow", action="store_true",
                    help="stage 3: never fly on the camera; hold on mocap over the pad and log the camera")
    ap.add_argument("--switch-after", type=float, default=0.5, help="s of steady tag before HOLD_TAG")
    args = ap.parse_args()
    hover_thr = args.hover_thr if args.hover_thr is not None else mh.load_hover()
    if args.shadow and args.no_mocap:
        ap.error("--shadow needs mocap")
    if "://" in args.broker:
        args.broker = args.broker.split("://", 1)[1].rstrip("/")
    max_thr = clamp(args.max_thr, 0, 100)
    goal_h = clamp(args.height, GOAL_H_MIN, GOAL_H_MAX)
    kd_mocap = mh.KD_XY         # flight-tested on mocap; HOLD_TAG uses the camera-tuned cfg.KD_XY
    hd_off = mh.load_heading_offset()   # mocap heading -> drone nose (conttroller_test/heading_cal.py)

    if not sys.stdin.isatty():
        print("Run this from a terminal window (keys are needed).")
        sys.exit(1)

    mocap = None
    if not args.no_mocap:
        mocap = MocapSubscriber(args.broker, args.mqtt_port, [args.topic, args.pad_topic],
                                client_id=args.client_id)
        try:
            mocap.connect()
        except OSError as e:
            print(f"cannot reach mocap broker {args.broker}:{args.mqtt_port}: {e}  (use --no-mocap for tag only)")
            sys.exit(1)
    droneServer.SEND_PERIOD_S = mh.COMMAND_PERIOD_S
    link = BleLink(args.ble_name)
    tag = TagSource(cfg, link=link)
    link.start()
    print(__doc__[__doc__.index("Keys - MANUAL"):__doc__.index("Every run")].rstrip())
    print(f"goal {goal_h:.2f} m above tag {cfg.TAG_ID} | mocap {'OFF' if mocap is None else args.broker}"
          f" | heading offset {hd_off:+.0f}°"
          f" | hover estimate {hover_thr} | KD_XY mocap {kd_mocap} / tag {cfg.KD_XY}\nconnecting...")

    LOG_DIR.mkdir(exist_ok=True)
    log_path = LOG_DIR / time.strftime("taghold_%Y%m%d-%H%M%S.csv")
    f = open(log_path, "w", newline="")
    log = csv.DictWriter(f, fieldnames=FIELDS)
    log.writeheader()

    ctl = mh.HoldController()
    seq = mh.TakeoffSequence(hover_thr, args.burst, max_thr)
    mode = "MANUAL"
    thr = 0
    steer = {"pit": [0, 0.0], "rol": [0, 0.0]}
    note = ""
    t_handoff = None
    t_hold = None
    hold_thr_sum, hold_thr_n = 0.0, 0
    t_tag_steady = None         # since when the tag has been fresh without a break
    t_disagree = None
    n_switch = n_fallback = 0
    t0 = time.monotonic()
    t_prev = t0
    quit_ = False

    def to_manual(why, land=False):
        nonlocal mode, note, thr
        if land:
            link.press(BTN_LAND)
            thr = 0
        mode = "MANUAL"
        note = why

    def hover_now():
        return clamp(ctl.hover + ctl.i_h, 0, max_thr)

    def enter_hold(new_mode, pos, heading, frame_heading_from=None, hover=None):
        """Engage HoldController in a (possibly new) position frame, keeping learned trim."""
        nonlocal mode, t_hold, hold_thr_sum, hold_thr_n
        carried = None
        if frame_heading_from is not None and mode in ("HOLD_MOCAP", "HOLD_TAG"):
            carried = carry_integrators(ctl, frame_heading_from, heading)
        ctl.engage(pos, heading, hover if hover is not None else hover_now())
        if carried:
            ctl.i_x, ctl.i_z = carried
        mode = new_mode
        if t_hold is None:
            t_hold = time.monotonic()

    try:
        with Keys() as keys:
            while not quit_:
                now = time.monotonic()
                dt = now - t_prev
                t_prev = now
                snap = link.snapshot()
                state, _hz, _gyro = fc_fields(snap)
                s = snap["state"] or {}

                # ---- mocap (drone + pad)
                m_pos = m_hd = m_vel = pad = pad_hd = None
                m_age = 1e9
                pad_fresh = False
                if mocap is not None:
                    bodies, _ = mocap.snapshot()
                    b = bodies.get(args.topic)
                    if b and b[1] is not None:
                        m_pos, m_hd, _tl, m_vel, _r, m_age = b
                        m_hd = mh.wrap180(m_hd + hd_off)
                    pb = bodies.get(args.pad_topic)
                    if pb:
                        pad, pad_hd, _, _, _, pad_age = pb
                        pad_fresh = pad_age < mh.MOCAP_FRESH_S * 3
                m_fresh = m_pos is not None and m_age < mh.MOCAP_FRESH_S
                m_alive = m_pos is not None and m_age < mh.MOCAP_COAST_S

                # ---- camera tag
                ts = tag.snapshot(now)
                if ts:
                    t_pos, t_hd, _t_tilt, t_vel, t_rate, t_age = ts
                else:
                    t_pos = t_hd = t_vel = None
                    t_rate, t_age = 0, 1e9
                t_fresh = ts is not None and t_age < cfg.TAG_FRESH_S
                t_alive = ts is not None and t_age < cfg.TAG_COAST_S
                if t_fresh:
                    t_tag_steady = t_tag_steady or now
                else:
                    t_tag_steady = None
                tag_steady = t_tag_steady is not None and now - t_tag_steady >= args.switch_after

                # ---- camera vs mocap: where is the drone relative to the pad?
                # calibrated (PAD_TAG_ROT_DEG set): compare full positions in the pad frame;
                # otherwise only the distance from the pad (blind to a mirrored axis / rotation)
                dist_tag = dh_tag = dist_m = dh_m = None
                gap_xy = None
                if t_fresh:
                    dist_tag, dh_tag = math.hypot(t_pos[0], t_pos[2]), t_pos[1]
                if m_fresh and pad_fresh and pad_hd is not None:
                    mp = pad_frame(m_pos, m_hd, pad, pad_hd)
                    dist_m, dh_m = math.hypot(mp[0], mp[2]), mp[1]
                    if dist_tag is not None:
                        tp = tag_in_pad(cfg, t_pos[0], t_pos[2])
                        gap_xy = (math.hypot(tp[0] - mp[0], tp[1] - mp[2]) if tp is not None
                                  else abs(dist_tag - dist_m))
                disagree = gap_xy is not None and (gap_xy > DISAGREE_M or abs(dh_tag - dh_m) > DISAGREE_M)
                if disagree:
                    t_disagree = t_disagree or now
                else:
                    t_disagree = None

                # ---- keys
                pressed = []
                while (k := keys.get()) is not None:
                    pressed.append(k)
                    if k == " ":
                        kill(link)
                        mode, thr, note = "MANUAL", 0, "KILL sent"
                        while (k2 := keys.get()) is not None:
                            if k2 == "q":
                                quit_ = True
                        state = 0
                        break
                    if k == "l":
                        to_manual("LAND sent", land=True)
                        while (k2 := keys.get()) is not None:
                            if k2 == "q":
                                quit_ = True
                        state = 2
                        break
                    if k == "q":
                        quit_ = True
                        break
                    if mode == "MANUAL":
                        if k == "up":
                            thr = min(max_thr, thr + THR_STEP)
                        elif k == "down":
                            thr = max(0, thr - THR_STEP)
                        elif k == "0":
                            thr = 0
                        elif k in STEER:
                            axis, sign = STEER[k]
                            steer[axis] = [sign * args.nudge, now + NUDGE_S]
                        elif k == "e":
                            thr = 0
                            link.set_sticks(thr=0)
                            time.sleep(0.1)
                            link.press(BTN_ARM)
                            note = "ARM sent"
                        elif k == "t":
                            if mocap is None:
                                note = "take-off needs mocap (--no-mocap: fly up by hand, then h)"
                            elif state != 1:
                                note = "take-off refused: not armed"
                            elif not m_fresh:
                                note = f"take-off refused: no fresh mocap ({args.topic})"
                            elif m_pos[1] > mh.ON_GROUND_MAX_H:
                                note = f"take-off refused: already {m_pos[1]:.2f} m up"
                            else:
                                seq.start(now, m_pos[1])
                                steer = {"pit": [0, 0.0], "rol": [0, 0.0]}
                                mode = "TAKEOFF"
                                note = "TAKE-OFF"
                        elif k == "h":
                            if args.shadow:
                                note = "shadow mode: camera hold disabled"
                            elif state != 1:
                                note = "hold refused: not armed"
                            elif not t_fresh:
                                note = "hold refused: tag not in view"
                            elif t_pos[1] < mh.MIN_ENGAGE_HEIGHT:
                                note = f"hold refused: {t_pos[1]:.2f} m above the tag"
                            elif thr < mh.MIN_ENGAGE_THR:
                                note = f"hold refused: throttle {thr} < {mh.MIN_ENGAGE_THR}"
                            else:
                                enter_hold("HOLD_TAG", t_pos, t_hd, hover=thr)
                                hold_thr_sum, hold_thr_n, t_hold = 0.0, 0, now
                                steer = {"pit": [0, 0.0], "rol": [0, 0.0]}
                                n_switch += 1
                                note = f"HOLD_TAG engaged, gliding to {goal_h:.2f} m over the tag"
                    elif mode == "TAKEOFF":
                        thr = 0
                        to_manual("take-off aborted (key)")
                    else:   # HOLD_MOCAP / HOLD_TAG
                        if k == "m":
                            thr = int(round(hover_now()))
                            to_manual(f"back to MANUAL at throttle {thr}")
                        elif k in ("up", "down"):
                            goal_h = clamp(goal_h + (HEIGHT_STEP if k == "up" else -HEIGHT_STEP),
                                           GOAL_H_MIN, GOAL_H_MAX)
                            note = f"goal {goal_h:.2f} m above the tag"
                        elif k == "g" and mode == "HOLD_MOCAP":
                            if args.shadow:
                                note = "shadow mode: camera hold disabled"
                            elif t_fresh:
                                enter_hold("HOLD_TAG", t_pos, t_hd, frame_heading_from=m_hd)
                                n_switch += 1
                                note = "HOLD_TAG (g)"
                            else:
                                note = "tag not in view"
                        elif k == "b" and mode == "HOLD_TAG":
                            if m_fresh:
                                enter_hold("HOLD_MOCAP", m_pos, m_hd, frame_heading_from=t_hd)
                                note = "HOLD_MOCAP (b)"
                            else:
                                note = "no fresh mocap"

                # ---- control
                rol_cmd = pit_cmd = yaw_cmd = 0
                dbg = {}
                coasting = False
                if mode == "TAKEOFF":
                    if state != 1:
                        to_manual("drone no longer ARMED")
                    elif not m_alive:
                        if seq.phase == "SPINUP":
                            thr = 0
                            to_manual("MOCAP LOST during spin-up -> throttle 0")
                        else:
                            to_manual("MOCAP LOST -> LAND", land=True)
                    else:
                        phase, t_thr = seq.update(now, m_pos[1], m_vel[1], m_fresh, dt)
                        if phase == "LIFTOFF":
                            enter_hold("HOLD_MOCAP", m_pos, m_hd, hover=hover_thr)
                            ctl.target[1] = clamp(seq.ground_h + args.takeoff_height,
                                                  mh.MIN_TARGET_HEIGHT, mh.MAX_TARGET_HEIGHT)
                            t_handoff = t_hold = now
                            hold_thr_sum, hold_thr_n = 0.0, 0
                            note = f"airborne -> HOLD_MOCAP at {ctl.target[1]:.2f} m, waiting for the tag"
                        elif phase == "TIMEOUT":
                            thr = 0
                            to_manual("no lift-off -> throttle 0 (raise --hover-thr?)")
                        else:
                            thr = t_thr
                if (mode == "HOLD_MOCAP" and t_handoff is not None and now - t_handoff < mh.TAKEOFF_FAIL_WINDOW_S
                        and now - t_handoff > mh.LIFTOFF_FAIL_S and m_fresh and m_pos[1] < seq.ground_h + 0.02):
                    thr = 0
                    to_manual("fell back to the ground after take-off -> throttle 0")

                tilt_bad = abs(s.get("roll") or 0) > mh.MAX_TILT_ABORT or abs(s.get("pitch") or 0) > mh.MAX_TILT_ABORT
                if mode == "HOLD_TAG":
                    if state != 1:
                        to_manual("drone no longer ARMED")
                    elif tilt_bad:
                        to_manual("TILT TOO LARGE -> LAND", land=True)
                    elif not t_alive or (t_disagree is not None and now - t_disagree > DISAGREE_S):
                        why = (f"TAG LOST ({t_age:.2f}s)" if not t_alive else
                               f"camera vs mocap {gap_xy:.2f} m apart, heights {dh_tag:.2f}/{dh_m:.2f} m")
                        if m_fresh:
                            enter_hold("HOLD_MOCAP", m_pos, m_hd, frame_heading_from=t_hd if t_hd is not None else m_hd)
                            n_fallback += 1
                            t_tag_steady = None
                            note = why + " -> HOLD_MOCAP here"
                        else:
                            to_manual(why + " -> LAND", land=True)
                    elif not t_fresh:
                        coasting = True
                        thr = int(round(hover_now()))
                    elif (math.hypot(t_pos[0] - ctl.target[0], t_pos[2] - ctl.target[2]) > mh.BOX_M
                          or t_pos[1] > mh.MAX_HEIGHT_M):
                        to_manual("LEFT THE BOX (camera) -> LAND", land=True)
                    else:
                        glide(ctl, (0.0, goal_h, 0.0), mh.LOOP_S)
                        mh.KD_XY = cfg.KD_XY
                        (rol_cmd, pit_cmd, yaw_cmd, thr), dbg = ctl.update(t_pos, t_vel, t_hd, dt, max_thr)
                elif mode == "HOLD_MOCAP":
                    if state != 1:
                        to_manual("drone no longer ARMED")
                    elif not m_alive:
                        to_manual(f"MOCAP LOST ({m_age:.2f}s) -> LAND", land=True)
                    elif tilt_bad:
                        to_manual("TILT TOO LARGE -> LAND", land=True)
                    elif not m_fresh:
                        coasting = True
                        thr = int(round(hover_now()))
                    elif (math.hypot(m_pos[0] - ctl.target[0], m_pos[2] - ctl.target[2]) > mh.BOX_M
                          or m_pos[1] > mh.MAX_HEIGHT_M):
                        to_manual("LEFT THE BOX -> LAND", land=True)
                    elif (tag_steady and not args.shadow and not disagree and t_pos[1] >= mh.MIN_ENGAGE_HEIGHT
                          and n_fallback < 3):
                        enter_hold("HOLD_TAG", t_pos, t_hd, frame_heading_from=m_hd)
                        n_switch += 1
                        note = f"tag steady -> HOLD_TAG, gliding to {goal_h:.2f} m over the tag"
                        mh.KD_XY = cfg.KD_XY
                        (rol_cmd, pit_cmd, yaw_cmd, thr), dbg = ctl.update(t_pos, t_vel, t_hd, dt, max_thr)
                    else:
                        if args.shadow and pad_fresh and t_handoff is not None and now - t_handoff > 2.0:
                            # shadow: mocap flies the drone to goal_h over the pad (like track_pad)
                            glide(ctl, (pad[0], pad[1] + goal_h, pad[2]), mh.LOOP_S)
                        mh.KD_XY = kd_mocap
                        (rol_cmd, pit_cmd, yaw_cmd, thr), dbg = ctl.update(m_pos, m_vel, m_hd, dt, max_thr)
                if mode in ("HOLD_MOCAP", "HOLD_TAG") and not coasting and t_hold and now - t_hold > 2.0:
                    hold_thr_sum += thr
                    hold_thr_n += 1
                if mode == "MANUAL":
                    for axis in steer:
                        if now >= steer[axis][1]:
                            steer[axis][0] = 0
                    rol_cmd, pit_cmd = steer["rol"][0], steer["pit"][0]
                if state != 1:
                    if mode != "MANUAL":
                        to_manual("drone no longer ARMED")
                    thr = rol_cmd = pit_cmd = yaw_cmd = 0
                    steer = {"pit": [0, 0.0], "rol": [0, 0.0]}
                link.set_sticks(rol=rol_cmd, pit=pit_cmd, yaw=yaw_cmd, thr=thr)

                # ---- log
                raw = tag.raw
                motors = s.get("motors") or [None] * 4
                tgt = ctl.target if mode in ("HOLD_MOCAP", "HOLD_TAG") else [None] * 3
                fmt = lambda v, n=3: "" if v is None else f"{v:.{n}f}"  # noqa: E731
                log.writerow({
                    "t": f"{now - t0:.3f}", "mode": mode + (":" + seq.phase if mode == "TAKEOFF" else ":COAST" if coasting else ""),
                    "keys": " ".join(pressed), "state": STATE_NAMES.get(state, "--"),
                    "tag_flags": raw[0] if raw else "", "tag_seq": raw[1] if raw else "",
                    "tag_age_ms": raw[2] if raw else "", "tag_x_mm": raw[5] if raw else "",
                    "tag_y_mm": raw[6] if raw else "", "tag_z_mm": raw[7] if raw else "",
                    "tag_yaw_cdeg": raw[8] if raw else "", "tag_q": raw[4] if raw else "",
                    "tag_age_s": fmt(t_age if ts else None),
                    "tx": fmt(t_pos[0] if t_pos else None), "th": fmt(t_pos[1] if t_pos else None),
                    "tz": fmt(t_pos[2] if t_pos else None), "tvx": fmt(t_vel[0] if t_vel else None),
                    "tvh": fmt(t_vel[1] if t_vel else None), "tvz": fmt(t_vel[2] if t_vel else None),
                    "t_heading": fmt(t_hd, 1), "mocap_age": fmt(m_age if m_pos else None),
                    "mx": fmt(m_pos[0] if m_pos else None), "my": fmt(m_pos[1] if m_pos else None),
                    "mz": fmt(m_pos[2] if m_pos else None), "m_heading": fmt(m_hd, 1),
                    "pad_x": fmt(pad[0] if pad else None), "pad_y": fmt(pad[1] if pad else None),
                    "pad_z": fmt(pad[2] if pad else None), "pad_heading": fmt(pad_hd, 1),
                    "dist_tag": fmt(dist_tag), "dist_mocap": fmt(dist_m), "dh_tag": fmt(dh_tag), "dh_mocap": fmt(dh_m), "gap_xy": fmt(gap_xy),
                    "target_x": fmt(tgt[0]), "target_h": fmt(tgt[1]), "target_z": fmt(tgt[2]),
                    "e_fwd": fmt(dbg.get("e_fwd")), "e_right": fmt(dbg.get("e_right")),
                    "e_h": fmt(dbg.get("eh")), "e_psi": fmt(dbg.get("e_psi"), 1),
                    "roll_cmd": rol_cmd, "pitch_cmd": pit_cmd, "yaw_cmd": yaw_cmd, "thr_cmd": thr,
                    "roll": s.get("roll"), "pitch": s.get("pitch"),
                    "m1": motors[0], "m2": motors[1], "m3": motors[2], "m4": motors[3],
                    "bat_v": s.get("battery_v"), "note": note})

                # ---- status line
                st = STATE_NAMES.get(state, "--")
                if ts:
                    tag_txt = (f"tag {t_rate:2d}Hz age {t_age:.2f}s pos {t_pos[0]:+.2f} {t_pos[2]:+.2f} "
                               f"h {t_pos[1]:.2f}" if t_age < 2 else "tag LOST")
                else:
                    tag_txt = "tag: none yet"
                chk = ""
                if gap_xy is not None:
                    chk = f" | cam vs mocap {gap_xy:.2f} m, h {dh_tag - dh_m:+.2f}"
                if mode in ("HOLD_TAG", "HOLD_MOCAP") and dbg:
                    info = f"err f{dbg['e_fwd']:+.2f} r{dbg['e_right']:+.2f} up{dbg['eh']:+.2f}"
                elif mode == "TAKEOFF":
                    info = f"take-off {seq.phase}"
                else:
                    info = ""
                sys.stdout.write(f"\r[{mode:<10}|{st:<8}] THR {thr:3d} | {tag_txt}{chk} | {info} | "
                                 f"BAT {s.get('battery_v') or 0:.2f}V" + (f"  << {note}" if note else "") + "\x1b[K")
                sys.stdout.flush()
                time.sleep(max(0.0, mh.LOOP_S - (time.monotonic() - now)))
    except KeyboardInterrupt:
        pass
    finally:
        kill(link)
        print("\nKILL sent, disconnecting.")
        time.sleep(0.4)
        link.stop()
        if mocap is not None:
            mocap.stop()
        f.close()
        st = tag.stats()
        print(f"tag packets: {st['received']} received, {st['valid']} with the tag, {st['no_tag']} without, "
              f"{st['missed']} lost ({st['missed_pct']:.1f} %), wrong id {st['wrong_id']}")
        print(f"switches to HOLD_TAG: {n_switch}, fallbacks to HOLD_MOCAP: {n_fallback}")
        if hold_thr_n * mh.LOOP_S >= mh.HOVER_LEARN_MIN_S:
            learned = hold_thr_sum / hold_thr_n
            mh.save_hover(learned)
            print(f"hover throttle learned: {learned:.1f} (saved to {mh.HOVER_FILE.name})")
        print(f"log: {log_path}")


if __name__ == "__main__":
    main()
