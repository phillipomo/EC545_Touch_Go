#!/usr/bin/env python3
"""
Take off, then hover ~1.2 m above the `landing_pad` rigid body and follow it.

    .venv/bin/python conttroller_test/track_pad.py
    .venv/bin/python conttroller_test/track_pad.py --height 1.0 --move-threshold 0.3

State machine:
  WAIT     armed or not, on the ground. e = arm, t = start (needs fresh drone + pad mocap)
  TAKEOFF  spin-up + burst (mocap_hold.TakeoffSequence) -> hold at 0.5 m over the take-off spot
  HOVER    hold there; once at height, wait --hover-s (1 s)
  TRANSIT  glide to --height above the pad (<= 0.3 m/s sideways, 0.2 m/s up/down),
           following the pad if it is still moving
  TRACK    hold above the pad. The pad position on arrival is the ANCHOR. If the pad
           moves more than --move-threshold (0.25 m) from the anchor -> TRANSIT again.
  MANUAL   you fly (m from any flight state); h = back to the mission (HOVER here)

Keys:
  e  ARM          t  START (take off)      space  KILL     l  LAND     q  kill and quit
  up/down        height above the pad +/-0.1 m (in flight) / throttle +/-1 (MANUAL)
  p              pause / resume tracking (holds where it is)
  m              MANUAL (throttle = hover estimate)       h  resume the mission from MANUAL
  w/s a/d        tilt nudges in MANUAL

Pad lost (no data for PAD_FRESH_S): the drone keeps holding its current target.
Drone mocap gaps / tilt / box / ceiling failsafes are the same as mocap_hold.py.
Every run is logged to conttroller_test/logs/track_<time>.csv.
"""

import argparse
import csv
import math
import sys
import time
from pathlib import Path

import mocap_hold as mh                                              # also puts flight_con on sys.path
import droneServer
from droneServer import BTN_LAND, BleLink
from drone_mocap_viewer import DEFAULT_BROKER, DEFAULT_PORT, DEFAULT_TOPIC, MocapSubscriber
from fc_control import BTN_ARM, NUDGE_S, STATE_NAMES, STEER, THR_STEP, fc_fields, kill
from hover import Keys
from mocap_hold import HoldController, TakeoffSequence, clamp

DEFAULT_PAD_TOPIC = "rb/landing_pad"
HEIGHT_ABOVE_PAD = 1.2
TAKEOFF_H = 0.5          # first hold height above the take-off spot
HOVER_S = 1.0
HOVER_READY_DH = 0.10    # within this of the take-off height = "at height"
MOVE_THRESHOLD = 0.25    # m the pad must move from the anchor before the drone follows
V_XY = 0.30              # m/s glide speed of the target, sideways
V_Z = 0.20               # m/s glide speed of the target, up/down
ARRIVE_M = 0.12          # drone within this of the goal ...
ARRIVE_V = 0.15          # ... and slower than this -> TRACK
GOAL_MIN_H, GOAL_MAX_H = 0.4, 1.8
HEIGHT_MIN, HEIGHT_MAX = 0.3, 1.6   # allowed --height / up-down adjustments
MAX_HEIGHT_ABORT = 2.1   # drone above this -> LAND
RADIUS = 2.5             # goal kept within this of the take-off point
PAD_FRESH_S = 0.3
LOG_DIR = Path(__file__).with_name("logs")

FLYING = ("HOVER", "TRANSIT", "TRACK")


class PadMission:
    """HOVER -> TRANSIT -> TRACK logic. Moves ctl.target / ctl.target_vel; the
    HoldController does the flying. Pure logic, so the simulator can drive it."""

    def __init__(self, ctl, height=HEIGHT_ABOVE_PAD, move_threshold=MOVE_THRESHOLD,
                 radius=RADIUS, hover_s=HOVER_S):
        self.ctl = ctl
        self.height, self.move_threshold, self.radius, self.hover_s = height, move_threshold, radius, hover_s
        self.state = "WAIT"
        self.paused = False
        self.goal = None
        self.anchor = None
        self.pad_shift = 0.0
        self.note = ""

    def start_hold(self, now, home_pos):
        """Called when the drone is airborne and the HoldController is engaged."""
        self.state = "HOVER"
        self.home = (home_pos[0], home_pos[2])
        self.t_ready = None
        self.anchor = None
        self.goal = None

    def goal_from_pad(self, pad):
        gx, gz = pad[0], pad[2]
        dx, dz = gx - self.home[0], gz - self.home[1]
        d = math.hypot(dx, dz)
        self.note = ""
        if d > self.radius:                                   # stay near the take-off point
            gx, gz = self.home[0] + dx / d * self.radius, self.home[1] + dz / d * self.radius
            self.note = f"pad {d:.1f} m away: holding at the {self.radius} m limit"
        return [gx, clamp(pad[1] + self.height, GOAL_MIN_H, GOAL_MAX_H), gz]

    def change_height(self, d):
        self.height = clamp(round(self.height + d, 2), HEIGHT_MIN, HEIGHT_MAX)
        if self.state == "TRACK":                             # glide to the new height
            self.state = "TRANSIT"

    def _glide(self, dt):
        """Move the target toward the goal at limited speed; set target_vel to match.
        Returns True once the target sits on the goal."""
        t, g = self.ctl.target, self.goal
        dx, dz = g[0] - t[0], g[2] - t[2]
        d = math.hypot(dx, dz)
        if d <= V_XY * dt:
            t[0], t[2], vx, vz = g[0], g[2], 0.0, 0.0
        else:
            vx, vz = dx / d * V_XY, dz / d * V_XY
            t[0] += vx * dt
            t[2] += vz * dt
        dh = g[1] - t[1]
        if abs(dh) <= V_Z * dt:
            t[1], vy = g[1], 0.0
        else:
            vy = math.copysign(V_Z, dh)
            t[1] += vy * dt
        self.ctl.target_vel = [vx, vy, vz]
        return vx == 0.0 and vy == 0.0 and vz == 0.0

    def update(self, now, dt, pos, vel, pad, pad_fresh):
        self.ctl.target_vel = [0.0, 0.0, 0.0]
        tracking = pad_fresh and not self.paused
        if self.state == "HOVER":
            if abs(self.ctl.target[1] - pos[1]) < HOVER_READY_DH:
                self.t_ready = self.t_ready or now
                if now - self.t_ready >= self.hover_s and tracking:
                    self.state = "TRANSIT"
            else:
                self.t_ready = None
        elif self.state == "TRANSIT":
            if tracking:                                      # pad lost / paused: target stays put
                self.goal = self.goal_from_pad(pad)
                at_goal = self._glide(dt)
                err = math.dist(pos, self.goal)
                speed = math.hypot(vel[0], vel[1], vel[2])
                if at_goal and err < ARRIVE_M and speed < ARRIVE_V:
                    self.state = "TRACK"
                    self.anchor = list(pad)
                    self.pad_shift = 0.0
        elif self.state == "TRACK":
            if tracking:
                self.pad_shift = math.hypot(pad[0] - self.anchor[0], pad[2] - self.anchor[2])
                if self.pad_shift > self.move_threshold or abs(pad[1] - self.anchor[1]) > self.move_threshold:
                    self.state = "TRANSIT"
        return self.state


FIELDS = ["t", "state", "keys", "armed", "drone_age", "x", "y_up", "z", "vx", "vy", "vz", "heading",
          "tx", "ty", "tz", "tvx", "tvy", "tvz", "gx", "gy", "gz", "pad_x", "pad_y", "pad_z", "pad_age",
          "anchor_x", "anchor_z", "pad_shift", "height_above_pad", "roll_cmd", "pitch_cmd", "yaw_cmd",
          "thr_cmd", "roll", "pitch", "m1", "m2", "m3", "m4", "bat_v", "note"]


def main():
    ap = argparse.ArgumentParser(description="Hover above the landing pad and follow it")
    ap.add_argument("--height", type=float, default=HEIGHT_ABOVE_PAD, help="m above the pad")
    ap.add_argument("--move-threshold", type=float, default=MOVE_THRESHOLD)
    ap.add_argument("--hover-s", type=float, default=HOVER_S)
    ap.add_argument("--radius", type=float, default=RADIUS)
    ap.add_argument("--max-thr", type=int, default=95)
    ap.add_argument("--hover-thr", type=int, default=None)
    ap.add_argument("--burst", type=int, default=mh.BURST)
    ap.add_argument("--nudge", type=int, default=25)
    ap.add_argument("--broker", default=DEFAULT_BROKER)
    ap.add_argument("--mqtt-port", type=int, default=DEFAULT_PORT)
    ap.add_argument("--topic", default=DEFAULT_TOPIC, help="drone rigid body")
    ap.add_argument("--pad-topic", default=DEFAULT_PAD_TOPIC, help="landing pad rigid body")
    ap.add_argument("--client-id", default="drone545_track")
    ap.add_argument("--ble-name", default="pyDrone")
    args = ap.parse_args()
    if "://" in args.broker:
        args.broker = args.broker.split("://", 1)[1].rstrip("/")
    max_thr = clamp(args.max_thr, 0, 100)
    hover_thr = args.hover_thr if args.hover_thr is not None else mh.load_hover()
    height = clamp(args.height, HEIGHT_MIN, HEIGHT_MAX)

    if not sys.stdin.isatty():
        print("Run this from a terminal window (keys are needed).")
        sys.exit(1)

    mocap = MocapSubscriber(args.broker, args.mqtt_port, [args.topic, args.pad_topic], client_id=args.client_id)
    try:
        mocap.connect()
    except OSError as e:
        print(f"cannot reach mocap broker {args.broker}:{args.mqtt_port}: {e}")
        sys.exit(1)
    droneServer.SEND_PERIOD_S = mh.COMMAND_PERIOD_S
    link = BleLink(args.ble_name)
    link.start()
    print(__doc__[__doc__.index("Keys:"):__doc__.index("Pad lost")].rstrip())
    print(f"drone {args.topic} | pad {args.pad_topic} | {height} m above the pad, follow if it moves "
          f"> {args.move_threshold} m | hover estimate {hover_thr}\nconnecting...")

    LOG_DIR.mkdir(exist_ok=True)
    log_path = LOG_DIR / time.strftime("track_%Y%m%d-%H%M%S.csv")
    f = open(log_path, "w", newline="")
    log = csv.DictWriter(f, fieldnames=FIELDS)
    log.writeheader()

    ctl = HoldController()
    seq = TakeoffSequence(hover_thr, args.burst, max_thr)
    mission = PadMission(ctl, height, args.move_threshold, args.radius, args.hover_s)
    state = "WAIT"
    thr = 0
    steer = {"pit": [0, 0.0], "rol": [0, 0.0]}
    note = ""
    t_handoff = t_hold = None
    hold_thr_sum, hold_thr_n = 0.0, 0
    gap_count, gap_max, in_gap = 0, 0.0, False
    t0 = t_prev = time.monotonic()
    quit_ = False

    def abort(why, land=False):
        """Leave any flight state for WAIT (motors to 0 / LAND)."""
        nonlocal state, note, thr
        if land:
            link.press(BTN_LAND)
        thr = 0
        state = "WAIT"
        note = why

    try:
        with Keys() as keys:
            while not quit_:
                now = time.monotonic()
                dt = now - t_prev
                t_prev = now
                snap = link.snapshot()
                armed, _hz, _gyro = fc_fields(snap)
                bodies, _ = mocap.snapshot()
                body, pad_body = bodies.get(args.topic), bodies.get(args.pad_topic)
                if body:
                    pos, heading, _tilt, vel, _rate, age = body
                else:
                    pos, heading, vel, age = None, None, None, 1e9
                pad, pad_age = (pad_body[0], pad_body[5]) if pad_body else (None, 1e9)
                have = body is not None and heading is not None
                fresh, alive = have and age < mh.MOCAP_FRESH_S, have and age < mh.MOCAP_COAST_S
                pad_fresh = pad is not None and pad_age < PAD_FRESH_S
                if have and armed == 1:
                    if age > mh.MOCAP_FRESH_S:
                        gap_count += 0 if in_gap else 1
                        in_gap, gap_max = True, max(gap_max, age)
                    else:
                        in_gap = False
                coasting = False

                pressed = []
                while (k := keys.get()) is not None:
                    pressed.append(k)
                    if k in (" ", "l"):
                        if k == " ":
                            kill(link)
                            abort("KILL sent")
                            armed = 0
                        else:
                            abort("LAND sent", land=True)
                            armed = 2
                        while (k2 := keys.get()) is not None:   # discard, but never lose a quit
                            if k2 == "q":
                                quit_ = True
                        break
                    if k == "q":
                        quit_ = True
                        break
                    if state == "WAIT":
                        if k == "e":
                            link.set_sticks(thr=0)
                            time.sleep(0.1)
                            link.press(BTN_ARM)
                            note = "ARM sent"
                        elif k == "t":
                            if armed != 1:
                                note = "start refused: not armed (e)"
                            elif not fresh:
                                note = f"start refused: no fresh drone mocap ({args.topic})"
                            elif not pad_fresh:
                                note = f"start refused: landing pad not visible ({args.pad_topic})"
                            elif pos[1] > mh.ON_GROUND_MAX_H:
                                note = f"start refused: already {pos[1]:.2f} m up"
                            else:
                                seq.start(now, pos[1])
                                state = "TAKEOFF"
                                note = f"TAKE-OFF: burst {min(max_thr, hover_thr + args.burst)}"
                    elif state == "TAKEOFF":
                        abort("take-off aborted (key)")
                    elif state in FLYING:
                        if k == "up":
                            mission.change_height(+0.1)
                            note = f"height above pad {mission.height:.1f} m"
                        elif k == "down":
                            mission.change_height(-0.1)
                            note = f"height above pad {mission.height:.1f} m"
                        elif k == "p":
                            mission.paused = not mission.paused
                            note = "tracking PAUSED (holding here)" if mission.paused else "tracking resumed"
                        elif k == "m":
                            thr = int(clamp(round(ctl.hover + ctl.i_h), 0, max_thr))
                            state = "MANUAL"
                            note = f"MANUAL at throttle {thr} (h = resume mission)"
                    elif state == "MANUAL":
                        if k == "up":
                            thr = min(max_thr, thr + THR_STEP)
                        elif k == "down":
                            thr = max(0, thr - THR_STEP)
                        elif k == "0":
                            thr = 0
                        elif k in STEER:
                            axis, sign = STEER[k]
                            steer[axis] = [sign * args.nudge, now + NUDGE_S]
                        elif k == "h":
                            if not fresh or pos[1] < mh.MIN_ENGAGE_HEIGHT or thr < mh.MIN_ENGAGE_THR:
                                note = "resume refused: need fresh mocap, airborne, throttle >= 40"
                            else:
                                ctl.engage(pos, heading, thr)
                                mission.start_hold(now, pos)
                                state, t_handoff, t_hold = "HOVER", None, now
                                note = "mission resumed (HOVER)"

                rol_cmd = pit_cmd = yaw_cmd = 0
                s = snap["state"] or {}
                if state == "TAKEOFF":
                    if armed != 1:
                        abort("drone no longer ARMED")
                    elif not alive:
                        abort(f"MOCAP LOST (age {age:.2f}s)", land=seq.phase != "SPINUP")
                    else:
                        phase, t_thr = seq.update(now, pos[1], vel[1], fresh, dt)
                        if phase == "LIFTOFF":
                            ctl.engage(pos, heading, hover_thr)
                            ctl.target[1] = clamp(seq.ground_h + TAKEOFF_H, GOAL_MIN_H, GOAL_MAX_H)
                            mission.start_hold(now, pos)
                            state, t_handoff, t_hold = "HOVER", now, now
                            note = f"airborne -> HOVER at {ctl.target[1]:.2f} m"
                        elif phase == "TIMEOUT":
                            abort(f"no lift-off in {mh.BURST_TIMEOUT_S} s (raise --hover-thr?)")
                        else:
                            thr = t_thr
                if state in FLYING and t_handoff is not None and now - t_handoff < mh.TAKEOFF_FAIL_WINDOW_S:
                    if now - t_handoff > mh.LIFTOFF_FAIL_S and fresh and pos[1] < seq.ground_h + 0.02:
                        abort("fell back to the ground after take-off (raise --hover-thr?)")
                if state in FLYING:
                    if armed != 1:
                        abort("drone no longer ARMED")
                    elif not alive:
                        abort(f"MOCAP LOST (age {age:.2f}s) -> LAND", land=True)
                    elif abs(s.get("roll") or 0) > mh.MAX_TILT_ABORT or abs(s.get("pitch") or 0) > mh.MAX_TILT_ABORT:
                        abort("TILT TOO LARGE -> LAND", land=True)
                    elif not fresh:
                        coasting = True                   # short dropout: level at the hover estimate
                        ctl.target_vel = [0.0, 0.0, 0.0]
                        thr = int(clamp(round(ctl.hover + ctl.i_h), 0, max_thr))
                    elif math.dist(pos, ctl.target) > mh.BOX_M or pos[1] > MAX_HEIGHT_ABORT:
                        abort("TOO FAR FROM TARGET / TOO HIGH -> LAND", land=True)
                    else:
                        before = mission.state
                        mission.state = state
                        state = mission.update(now, dt, pos, vel, pad, pad_fresh)
                        if state != before:
                            note = {"TRANSIT": "pad moved -> following" if before == "TRACK" else "-> flying to the pad",
                                    "TRACK": "over the pad -> holding"}.get(state, note)
                        (rol_cmd, pit_cmd, yaw_cmd, thr), _dbg = ctl.update(pos, vel, heading, dt, max_thr)
                        if state in ("HOVER", "TRACK") and t_hold is not None and now - t_hold > 2.0:
                            hold_thr_sum += thr
                            hold_thr_n += 1
                if state == "MANUAL":
                    for axis in steer:
                        if now >= steer[axis][1]:
                            steer[axis][0] = 0
                    rol_cmd, pit_cmd = steer["rol"][0], steer["pit"][0]
                if armed != 1:                            # only ever command while ARMED
                    if state not in ("WAIT",):
                        abort("drone no longer ARMED")
                    thr = rol_cmd = pit_cmd = yaw_cmd = 0
                    steer = {"pit": [0, 0.0], "rol": [0, 0.0]}
                if state == "WAIT":
                    thr = rol_cmd = pit_cmd = yaw_cmd = 0
                link.set_sticks(rol=rol_cmd, pit=pit_cmd, yaw=yaw_cmd, thr=thr)

                # ---- log + status
                motors = s.get("motors") or [None] * 4
                flying = state in FLYING
                g, a, tv = mission.goal, mission.anchor, ctl.target_vel if flying else [None] * 3
                log.writerow({
                    "t": f"{now - t0:.3f}", "keys": " ".join(pressed), "armed": STATE_NAMES.get(armed, "--"),
                    "state": state + (":" + seq.phase if state == "TAKEOFF" else ":COAST" if coasting else
                                      ":PAUSED" if flying and mission.paused else ""),
                    "drone_age": f"{age:.3f}" if body else "",
                    "x": pos[0] if pos else "", "y_up": pos[1] if pos else "", "z": pos[2] if pos else "",
                    "vx": vel[0] if vel else "", "vy": vel[1] if vel else "", "vz": vel[2] if vel else "",
                    "heading": heading if heading is not None else "",
                    "tx": ctl.target[0] if flying else "", "ty": ctl.target[1] if flying else "",
                    "tz": ctl.target[2] if flying else "", "tvx": tv[0], "tvy": tv[1], "tvz": tv[2],
                    "gx": g[0] if flying and g else "", "gy": g[1] if flying and g else "",
                    "gz": g[2] if flying and g else "",
                    "pad_x": pad[0] if pad else "", "pad_y": pad[1] if pad else "", "pad_z": pad[2] if pad else "",
                    "pad_age": f"{pad_age:.3f}" if pad else "",
                    "anchor_x": a[0] if flying and a else "", "anchor_z": a[2] if flying and a else "",
                    "pad_shift": f"{mission.pad_shift:.3f}" if state == "TRACK" else "",
                    "height_above_pad": mission.height, "roll_cmd": rol_cmd, "pitch_cmd": pit_cmd,
                    "yaw_cmd": yaw_cmd, "thr_cmd": thr, "roll": s.get("roll"), "pitch": s.get("pitch"),
                    "m1": motors[0], "m2": motors[1], "m3": motors[2], "m4": motors[3],
                    "bat_v": s.get("battery_v"), "note": note or mission.note})

                pad_txt = f"pad {'OK' if pad_fresh else 'LOST'}"
                if flying and fresh:
                    info = f"err {math.dist(pos, ctl.target):.2f} m to target"
                    if state == "TRACK":
                        info += f" | pad moved {mission.pad_shift:.2f}/{mission.move_threshold:.2f} m"
                    elif state == "TRANSIT" and g:
                        info += f" | {math.dist(pos, g):.2f} m to goal"
                    elif state == "HOVER":
                        info += f" | at {pos[1]:.2f} m"
                elif coasting:
                    info = f"mocap gap {age:.2f}s - coasting"
                elif pos:
                    info = f"drone h {pos[1]:.2f} m"
                else:
                    info = "no drone mocap yet"
                sys.stdout.write(f"\r[{state:<7}|{STATE_NAMES.get(armed, '--'):<8}] THR {thr:3d} | {info} | "
                                 f"{pad_txt} | above pad {mission.height:.1f} m | BAT {s.get('battery_v') or 0:.2f}V"
                                 + (f"  << {note or mission.note}" if (note or mission.note) else "") + "\x1b[K")
                sys.stdout.flush()
                time.sleep(max(0.0, mh.LOOP_S - (time.monotonic() - now)))
    except KeyboardInterrupt:
        pass
    finally:
        kill(link)
        print("\nKILL sent, disconnecting.")
        time.sleep(0.4)
        link.stop()
        mocap.stop()
        f.close()
        print(f"mocap gaps > {mh.MOCAP_FRESH_S} s while armed: {gap_count}"
              + (f", longest {gap_max:.2f} s" if gap_count else ""))
        if hold_thr_n * mh.LOOP_S >= mh.HOVER_LEARN_MIN_S:
            learned = hold_thr_sum / hold_thr_n
            mh.save_hover(learned)
            print(f"hover throttle learned: {learned:.1f} (saved to {mh.HOVER_FILE.name})")
        print(f"log: {log_path}")


if __name__ == "__main__":
    main()
