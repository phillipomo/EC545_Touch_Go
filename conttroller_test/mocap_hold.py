#!/usr/bin/env python3
"""
Mocap position hold for the flight_con drone.

    .venv/bin/python conttroller_test/mocap_hold.py --max-thr 95

Easiest: arm (e), then press t. The drone spins up, bursts off the floor (so it
doesn't skid on its feet), and as soon as mocap sees it rising it hands over to HOLD
at --takeoff-height (0.5 m) above the spot it took off from.
Or fly manually exactly like fc_control.py and press h while hovering to lock the
current position, height and heading.

The hover throttle estimate is learned: after each flight with >= 5 s of HOLD the
mean HOLD throttle is saved to hover_thr.json and used as the next estimate
(it sets the take-off burst and HOLD's starting throttle). Override with --hover-thr.

Keys - MANUAL:
  e          ARM                      up/down  throttle +/-1     0  throttle to 0
  t          AUTO TAKE-OFF -> HOLD (armed, on the ground, mocap fresh)
  w/s a/d    tilt nudge (as fc_control)
  h          ENGAGE HOLD at the current position (must be armed, airborne, mocap fresh)
Keys - TAKE-OFF:
  any key    abort (throttle 0)        space  KILL
Keys - HOLD:
  w/s a/d    move the target 10 cm forward/back/left/right (drone's own directions)
  up/down    move the target 5 cm up/down
  m          back to MANUAL (throttle set to HOLD's hover estimate)   h  ignored (already holding)
Always:
  l          LAND        space  KILL        q  kill and quit

Mocap dropouts: gaps up to MOCAP_COAST_S are ridden out - in HOLD the drone coasts level
at its hover estimate, in TAKE-OFF the burst pauses at hover (never climbs blind).
Failsafes in HOLD -> LAND: mocap gap longer than MOCAP_COAST_S, drone more than
BOX_M from where hold was engaged (or above MAX_HEIGHT_M), tilt beyond MAX_TILT_ABORT.

Frames (measured 2026-11-22, flight_con/logs/mocap_20261122-133759.csv):
  Motive X, Z = floor, Y = up.  heading 0 = nose along +Z, clockwise = heading NEGATIVE.
  nose direction (x, z) = (sin h, cos h); right side = (-cos h, sin h).
Every run is logged to conttroller_test/logs/hold_<time>.csv.
"""

import argparse
import csv
import json
import math
import sys
import time
from pathlib import Path

sys.path.append(str(Path(__file__).resolve().parent.parent / "flight_con"))

import droneServer                                                   # noqa: E402
from droneServer import BTN_LAND, BleLink                            # noqa: E402
from drone_mocap_viewer import DEFAULT_BROKER, DEFAULT_PORT, DEFAULT_TOPIC, MocapSubscriber  # noqa: E402
from fc_control import (BTN_ARM, NUDGE_S, STATE_NAMES, STEER, THR_STEP,  # noqa: E402
                        fc_fields, kill)
from hover import Keys                                               # noqa: E402

# ---------------------------------------------------------------- tuning
# Physics used to pick gains (conservative: slow, well damped, tolerant of ~80 ms delay):
#   1 deg of tilt      -> g*tan(1 deg) = 0.17 m/s^2 sideways
#   1 throttle unit    -> ~0.25 m/s^2 up/down near hover (2 * 1 % / 80 % * g; THR_LIMIT 1.0)
#   flight_con stick   -> tilt: stick = deg * 100 / 20 (MAX_ANGLE 20 deg)
#                         yaw:  stick = deg/s * 100 / 120 (MAX_YAW_RATE 120 deg/s)
KP_XY = 5.8             # deg tilt per m of position error   (omega ~1.0 rad/s)
KD_XY = 9.4             # deg tilt per m/s of velocity        (damping ~0.8)
KI_XY = 2.0             # deg per m*s (soaks up trim / slow drift; simulated best)
I_XY_MAX = 3.0          # deg (covers a lean of up to ~3 deg beyond the drone trim)
I_SPEED = 0.15          # only integrate while moving slower than this (m/s): no windup
                        # during an approach, but a steady offset of any size gets removed
MAX_TILT = 5.0          # deg, hard limit on what hold may command

KP_Z = 12.0             # throttle units per m of height error (simulated best with take-off)
KD_Z = 12.0             # throttle units per m/s
KI_Z = 8.0              # throttle units per m*s (fixes a wrong hover estimate / battery)
I_Z_MAX = 8.0
THR_RANGE_UP = 10       # hold may raise throttle at most this much above the engage throttle
THR_RANGE_DOWN = 15     # ...and lower it this much (more room to brake a climb, e.g. after take-off)

K_YAW = 0.8             # yaw stick per deg of heading error (~1 deg/s per deg)
YAW_DEADBAND = 2.0      # deg
YAW_MAX = 20            # stick (24 deg/s)

TARGET_STEP_XY = 0.10   # m per w/a/s/d tap in HOLD
TARGET_STEP_Z = 0.05    # m per up/down tap in HOLD
MIN_ENGAGE_HEIGHT = 0.15
MIN_ENGAGE_THR = 40     # the engage throttle is the hover estimate: refuse if clearly not hovering
MIN_TARGET_HEIGHT, MAX_TARGET_HEIGHT = 0.25, 1.5

# failsafes
MOCAP_FRESH_S = 0.10    # mocap data younger than this is 'fresh' (normal max ~0.04-0.06 s)
MOCAP_COAST_S = 0.50    # gaps shorter than this are ridden out (coast); longer -> LAND
BOX_M = 1.0
MAX_HEIGHT_M = 2.0
MAX_TILT_ABORT = 20.0   # deg (drone's IMU) while in HOLD
LEVEL_OK_DEG = 2.0      # status line says LEVEL when |roll| and |pitch| are within this (check before arming)

# auto take-off (t): short spin-up, then a burst above hover until mocap sees lift-off,
# then hand over to HOLD. Avoids sitting light-footed on the floor (sliding, windup).
HOVER_THR = 79          # default; measured hold mean 79.7 at ~3.4 V (hold_20261122-135928)
HOVER_FILE = Path(__file__).with_name("hover_thr.json")   # learned: mean HOLD throttle of the last flight
HOVER_LEARN_MIN_S = 3.0  # learn from >= this much steady HOLD (after the first 2 s of HOLD)
TAKEOFF_FAIL_WINDOW_S = 3.0  # watch for 'fell back to the ground' this long after hand-off
SPINUP_BELOW = 20       # SPINUP throttle = HOVER_THR - this (props up to speed, still on the ground)
SPINUP_S = 0.25
BURST = 12              # BURST throttle = HOVER_THR + this
LIFTOFF_DH = 0.04       # m above the ground height = airborne -> hand over to HOLD
LIFTOFF_VUP = 0.25      # ...or rising faster than this (m/s): end the burst early, before it climbs fast
LIFTOFF_FAIL_S = 1.0    # after hand-off, back on the ground for this long -> abort (too heavy for --hover-thr)
BURST_TIMEOUT_S = 1.5   # no lift-off by then -> abort (throttle 0)
ON_GROUND_MAX_H = 0.10  # m: 't' only from the ground
TAKEOFF_H = 0.5         # m above the ground height

COMMAND_PERIOD_S = 0.03  # Bluetooth command rate in this script (~33 Hz, default is 20 Hz)
LOOP_S = 0.02            # control loop (50 Hz)
LOG_DIR = Path(__file__).with_name("logs")


def clamp(v, lo, hi):
    return lo if v < lo else hi if v > hi else v


def wrap180(a):
    return (a + 180.0) % 360.0 - 180.0


def world_to_body(dx, dz, heading_deg):
    """Room-frame (Motive x, z) vector -> (forward, right) for the drone's heading."""
    h = math.radians(heading_deg)
    s, c = math.sin(h), math.cos(h)
    return dx * s + dz * c, -dx * c + dz * s


def body_to_world(fwd, right, heading_deg):
    h = math.radians(heading_deg)
    s, c = math.sin(h), math.cos(h)
    return fwd * s - right * c, fwd * c + right * s


class HoldController:
    """Position/height/heading hold. pos = (x, y_up, z) in m, vel in m/s (Motive axes),
    heading in Motive degrees. Returns flight_con sticks (rol, pit, yaw, thr)."""

    def engage(self, pos, heading, thr, **_):
        self.target = list(pos)
        self.heading0 = heading
        self.hover = thr
        self.i_x = self.i_z = 0.0       # world-frame integrators (deg of tilt)
        self.i_h = 0.0                  # throttle units
        self.thr_resid = 0.0            # rounding remainder carried to the next packet
        # velocity of a MOVING target (m/s, Motive axes). 0 for a fixed hold. Used as
        # feed-forward: damping acts on (drone velocity - target velocity), so the drone
        # can follow a gliding target without lagging v*KD/KP behind it (track_pad.py).
        self.target_vel = [0.0, 0.0, 0.0]

    def move_target(self, d_fwd, d_right, d_up, heading):
        dx, dz = body_to_world(d_fwd, d_right, heading)
        self.target[0] += dx
        self.target[2] += dz
        self.target[1] = clamp(self.target[1] + d_up, MIN_TARGET_HEIGHT, MAX_TARGET_HEIGHT)

    def update(self, pos, vel, heading, dt, max_thr=100, **_):
        ex = self.target[0] - pos[0]
        ez = self.target[2] - pos[2]
        eh = self.target[1] - pos[1]

        # horizontal: integrate in the room frame (stays valid if the heading drifts),
        # then rotate errors, velocities and integrals into the drone's frame
        tv = self.target_vel
        rvx, rvy, rvz = vel[0] - tv[0], vel[1] - tv[1], vel[2] - tv[2]   # relative velocity
        if math.hypot(rvx, rvz) < I_SPEED:
            self.i_x = clamp(self.i_x + KI_XY * ex * dt, -I_XY_MAX, I_XY_MAX)
            self.i_z = clamp(self.i_z + KI_XY * ez * dt, -I_XY_MAX, I_XY_MAX)
        e_f, e_r = world_to_body(ex, ez, heading)
        v_f, v_r = world_to_body(rvx, rvz, heading)
        i_f, i_r = world_to_body(self.i_x, self.i_z, heading)
        pitch_deg = clamp(KP_XY * e_f - KD_XY * v_f + i_f, -MAX_TILT, MAX_TILT)   # + nose down -> forward
        roll_deg = clamp(KP_XY * e_r - KD_XY * v_r + i_r, -MAX_TILT, MAX_TILT)    # + right down -> right

        # height: throttle around the engage throttle
        if abs(rvy) < I_SPEED:
            self.i_h = clamp(self.i_h + KI_Z * eh * dt, -I_Z_MAX, I_Z_MAX)
        thr = self.hover + KP_Z * eh - KD_Z * rvy + self.i_h
        thr = clamp(thr, self.hover - THR_RANGE_DOWN, self.hover + THR_RANGE_UP)
        thr = clamp(thr, 0, max_thr)

        # heading: Motive heading is + counter-clockwise, drone yaw stick is + clockwise
        e_psi = wrap180(self.heading0 - heading)
        yaw = 0.0 if abs(e_psi) < YAW_DEADBAND else clamp(-K_YAW * e_psi, -YAW_MAX, YAW_MAX)

        # throttle dithering: packets carry whole numbers only (1 unit ~ 0.26 m/s^2), so
        # carry the rounding remainder forward - e.g. 74.6 goes out as 75,75,74,75,75,...
        # and the drone feels the average. Removes the slow +/-4 cm height wobble.
        thr_int = round(thr + self.thr_resid)
        self.thr_resid += thr - thr_int
        self.thr_resid = clamp(self.thr_resid, -1.0, 1.0)

        sticks = (round(roll_deg * 5), round(pitch_deg * 5), round(yaw), thr_int)
        dbg = {"ex": ex, "ez": ez, "eh": eh, "e_fwd": e_f, "e_right": e_r, "e_psi": e_psi,
               "roll_deg": roll_deg, "pitch_deg": pitch_deg}
        return sticks, dbg


def load_hover(default=HOVER_THR):
    try:
        return clamp(round(float(json.loads(HOVER_FILE.read_text())["hover_thr"])), 60, 92)
    except (OSError, ValueError, KeyError, TypeError):
        return default


def save_hover(value):
    HOVER_FILE.write_text(json.dumps({"hover_thr": round(value, 1)}) + "\n")


# Mocap heading -> drone nose. The rigid body's "forward" only matches the drone's nose
# if it was defined that way; after markers move it can be off by any angle (2026-12-08:
# ~90 deg -> every HOLD correction pushed sideways and the drone spiralled away).
# heading_cal.py measures it by sliding the drone nose-first; nose = mocap heading + offset.
HEADING_OFFSET_FILE = Path(__file__).with_name("heading_offset.json")
CAL_MIN_SLIDE_M = 0.25
CAL_MAX_TURN_DEG = 10.0


def load_heading_offset(default=0.0):
    try:
        return wrap180(float(json.loads(HEADING_OFFSET_FILE.read_text())["offset_deg"]))
    except (OSError, ValueError, KeyError, TypeError):
        return default


def save_heading_offset(deg):
    HEADING_OFFSET_FILE.write_text(json.dumps({"offset_deg": round(wrap180(deg), 1)}) + "\n")


def heading_offset_from_slide(p0, p1, h0, h1):
    """Drone slid straight forward (nose first) from p0 to p1 (Motive x, z); mocap headings
    h0, h1 at the start and end. Returns the offset to ADD to the mocap heading so it
    points along the nose (same convention as world_to_body: forward = (sin h, cos h))."""
    dx, dz = p1[0] - p0[0], p1[1] - p0[1]
    if math.hypot(dx, dz) < CAL_MIN_SLIDE_M:
        raise ValueError(f"slide only {math.hypot(dx, dz):.2f} m (need >= {CAL_MIN_SLIDE_M} m)")
    turn = wrap180(h1 - h0)
    if abs(turn) > CAL_MAX_TURN_DEG:
        raise ValueError(f"drone turned {turn:+.0f} deg while sliding (keep it pointing the same way)")
    h_mean = wrap180(h0 + turn / 2.0)
    h_move = math.degrees(math.atan2(dx, dz))
    return wrap180(h_move - h_mean)


class TakeoffSequence:
    """SPINUP -> BURST -> lift-off (or timeout). update() returns (phase, throttle):
    phase 'SPINUP' / 'BURST' while running, 'LIFTOFF' or 'TIMEOUT' when finished."""

    def __init__(self, hover=HOVER_THR, burst=BURST, max_thr=100):
        self.hover, self.burst, self.max_thr = hover, burst, max_thr

    def start(self, now, ground_h):
        self.phase, self.t_phase, self.ground_h = "SPINUP", now, ground_h
        self.waiting = False

    def update(self, now, height, v_up=0.0, fresh=True, dt=0.0):
        self.waiting = not fresh
        if not fresh:
            # mocap gap: freeze the phase clock and stop pushing. SPINUP keeps spinning on
            # the ground; BURST drops to the hover estimate so it can never climb blind.
            self.t_phase += dt
            if self.phase == "SPINUP":
                return "SPINUP", clamp(self.hover - SPINUP_BELOW, 0, self.max_thr)
            if self.phase == "BURST":
                return "BURST", clamp(self.hover, 0, self.max_thr)
        if self.phase == "SPINUP":
            if now - self.t_phase >= SPINUP_S:
                self.phase, self.t_phase = "BURST", now
            else:
                return "SPINUP", clamp(self.hover - SPINUP_BELOW, 0, self.max_thr)
        if self.phase == "BURST":
            if height > self.ground_h + LIFTOFF_DH or v_up > LIFTOFF_VUP:
                self.phase = "LIFTOFF"
            elif now - self.t_phase > BURST_TIMEOUT_S:
                self.phase = "TIMEOUT"
            else:
                return "BURST", clamp(self.hover + self.burst, 0, self.max_thr)
        return self.phase, 0


FIELDS = ["t", "mode", "keys", "state", "mocap_age", "x", "y_up", "z", "vx", "vy", "vz", "heading",
          "tx", "ty", "tz", "e_fwd", "e_right", "e_h", "e_psi", "roll_cmd", "pitch_cmd", "yaw_cmd",
          "thr_cmd", "roll", "pitch", "imu_tilt", "m_tilt", "m1", "m2", "m3", "m4", "bat_v", "note"]


def main():
    ap = argparse.ArgumentParser(description="Mocap position hold for flight_con")
    ap.add_argument("--max-thr", type=int, default=95)
    ap.add_argument("--nudge", type=int, default=25)
    ap.add_argument("--broker", default=DEFAULT_BROKER)
    ap.add_argument("--mqtt-port", type=int, default=DEFAULT_PORT)
    ap.add_argument("--topic", default=DEFAULT_TOPIC)
    ap.add_argument("--client-id", default="drone545_hold")
    ap.add_argument("--ble-name", default="pyDrone")
    ap.add_argument("--hover-thr", type=int, default=None,
                    help=f"hover throttle estimate (default: learned in {HOVER_FILE.name}, else {HOVER_THR})")
    ap.add_argument("--takeoff-height", type=float, default=TAKEOFF_H, help="m above the floor")
    ap.add_argument("--burst", type=int, default=BURST, help="take-off burst above hover")
    args = ap.parse_args()
    hover_src = "--hover-thr" if args.hover_thr is not None else (HOVER_FILE.name if HOVER_FILE.exists() else "default")
    hover_thr = args.hover_thr if args.hover_thr is not None else load_hover()
    hd_off = load_heading_offset()
    if "://" in args.broker:
        args.broker = args.broker.split("://", 1)[1].rstrip("/")
    max_thr = clamp(args.max_thr, 0, 100)

    if not sys.stdin.isatty():
        print("Run this from a terminal window (keys are needed).")
        sys.exit(1)

    mocap = MocapSubscriber(args.broker, args.mqtt_port, args.topic, client_id=args.client_id)
    try:
        mocap.connect()
    except OSError as e:
        print(f"cannot reach mocap broker {args.broker}:{args.mqtt_port}: {e}")
        sys.exit(1)
    droneServer.SEND_PERIOD_S = COMMAND_PERIOD_S
    link = BleLink(args.ble_name)
    link.start()
    print(__doc__[__doc__.index("Keys - MANUAL"):__doc__.index("Failsafes")].rstrip())
    print(f"mocap {args.broker} {args.topic} | throttle cap {max_thr} | hover estimate {hover_thr} ({hover_src})"
          f" | take-off to {args.takeoff_height} m | heading offset {hd_off:+.0f}°"
          f" ({HEADING_OFFSET_FILE.name if HEADING_OFFSET_FILE.exists() else 'none: run heading_cal.py'})"
          f"\nconnecting...")

    LOG_DIR.mkdir(exist_ok=True)
    log_path = LOG_DIR / time.strftime("hold_%Y%m%d-%H%M%S.csv")
    f = open(log_path, "w", newline="")
    log = csv.DictWriter(f, fieldnames=FIELDS)
    log.writeheader()

    ctl = HoldController()
    seq = TakeoffSequence(hover_thr, args.burst, max_thr)
    t_handoff = None        # set when HOLD was entered from a take-off
    hold_thr_sum, hold_thr_n, t_hold = 0.0, 0, None
    gap_count, gap_max, in_gap = 0, 0.0, False
    mode = "MANUAL"
    thr = 0
    steer = {"pit": [0, 0.0], "rol": [0, 0.0]}
    note = ""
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

    try:
        with Keys() as keys:
            while not quit_:
                now = time.monotonic()
                dt = now - t_prev
                t_prev = now
                snap = link.snapshot()
                state, hz, gyro = fc_fields(snap)
                bodies, _ = mocap.snapshot()
                body = bodies.get(args.topic)
                if body:
                    pos, heading, m_tilt, vel, rate, age = body
                    if heading is not None:
                        heading = wrap180(heading + hd_off)     # mocap heading -> drone nose
                else:
                    pos, heading, m_tilt, vel, rate, age = None, None, None, None, 0, 1e9
                have = body is not None and heading is not None
                mocap_fresh = have and age < MOCAP_FRESH_S
                mocap_alive = have and age < MOCAP_COAST_S
                if have and state == 1:                     # dropout statistics while armed
                    if age > MOCAP_FRESH_S:
                        if not in_gap:
                            gap_count += 1
                        in_gap = True
                        gap_max = max(gap_max, age)
                    else:
                        in_gap = False
                coasting = False

                pressed = []
                while (k := keys.get()) is not None:
                    pressed.append(k)
                    if k == " ":
                        kill(link)
                        mode, thr, note = "MANUAL", 0, "KILL sent"
                        while (k2 := keys.get()) is not None:   # discard, but never lose a quit
                            if k2 == "q":
                                quit_ = True
                        state = 0
                        break
                    if k == "l":
                        to_manual("LAND sent", land=True)
                        while (k2 := keys.get()) is not None:   # discard, but never lose a quit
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
                            if state != 1:
                                note = "take-off refused: not armed"
                            elif not mocap_fresh:
                                note = f"take-off refused: no fresh mocap ({args.topic})"
                            elif pos[1] > ON_GROUND_MAX_H:
                                note = f"take-off refused: already {pos[1]:.2f} m up (use h)"
                            else:
                                seq.start(now, pos[1])
                                steer = {"pit": [0, 0.0], "rol": [0, 0.0]}
                                mode = "TAKEOFF"
                                note = f"TAKE-OFF: burst {min(max_thr, hover_thr + args.burst)} until airborne"
                        elif k == "h":
                            if state != 1:
                                note = "hold refused: not armed"
                            elif not mocap_fresh:
                                note = f"hold refused: no fresh mocap ({args.topic})"
                            elif pos[1] < MIN_ENGAGE_HEIGHT:
                                note = f"hold refused: height {pos[1]:.2f} m < {MIN_ENGAGE_HEIGHT} (take off first)"
                            elif thr < MIN_ENGAGE_THR:
                                note = f"hold refused: throttle {thr} < {MIN_ENGAGE_THR} (hover first)"
                            else:
                                ctl.engage(pos, heading, thr)
                                steer = {"pit": [0, 0.0], "rol": [0, 0.0]}
                                mode, t_handoff, t_hold = "HOLD", None, now
                                hold_thr_sum, hold_thr_n = 0.0, 0
                                note = f"HOLD engaged at x {pos[0]:+.2f} z {pos[2]:+.2f} h {pos[1]:.2f}, thr {thr}"
                    elif mode == "TAKEOFF":
                        thr = 0
                        to_manual("take-off aborted (key)")
                    else:  # HOLD
                        if k == "h":
                            note = "already holding (m = back to manual)"
                        elif k == "m":
                            # hand back at HOLD's steady hover estimate (engage throttle +
                            # its learned correction), not the momentary throttle
                            thr = int(clamp(round(ctl.hover + ctl.i_h), 0, max_thr))
                            to_manual(f"back to MANUAL at throttle {thr}")
                        elif k in STEER:
                            axis, sign = STEER[k]
                            d = sign * TARGET_STEP_XY
                            ctl.move_target(d if axis == "pit" else 0, d if axis == "rol" else 0, 0, heading or 0)
                        elif k == "up":
                            ctl.move_target(0, 0, TARGET_STEP_Z, heading or 0)
                        elif k == "down":
                            ctl.move_target(0, 0, -TARGET_STEP_Z, heading or 0)

                rol_cmd = pit_cmd = yaw_cmd = 0
                dbg = {}
                if mode == "TAKEOFF":
                    if state != 1:
                        to_manual("drone no longer ARMED")
                    elif not mocap_alive:
                        if seq.phase == "SPINUP":                 # still on the ground: just stop
                            thr = 0
                            to_manual(f"MOCAP LOST during spin-up (age {age:.2f}s) -> throttle 0")
                        else:
                            to_manual(f"MOCAP LOST (age {age:.2f}s) -> LAND", land=True)
                    else:
                        phase, t_thr = seq.update(now, pos[1], vel[1], mocap_fresh, dt)
                        if phase == "LIFTOFF":
                            ctl.engage(pos, heading, hover_thr)
                            ctl.target[1] = clamp(seq.ground_h + args.takeoff_height,
                                                  MIN_TARGET_HEIGHT, MAX_TARGET_HEIGHT)
                            mode, t_handoff, t_hold = "HOLD", now, now
                            hold_thr_sum, hold_thr_n = 0.0, 0
                            note = f"airborne after {now - seq.t_phase:.2f} s burst -> HOLD at {ctl.target[1]:.2f} m"
                        elif phase == "TIMEOUT":
                            thr = 0
                            to_manual(f"no lift-off in {BURST_TIMEOUT_S} s -> throttle 0 (raise --hover-thr?)")
                        else:
                            thr = t_thr
                if mode == "HOLD" and t_handoff is not None and now - t_handoff < TAKEOFF_FAIL_WINDOW_S:
                    if now - t_handoff > LIFTOFF_FAIL_S and mocap_fresh and pos[1] < seq.ground_h + 0.02:
                        thr = 0
                        to_manual("fell back to the ground after take-off -> throttle 0 (raise --hover-thr?)")
                if mode == "HOLD":
                    s = snap["state"] or {}
                    if state != 1:
                        to_manual("drone no longer ARMED")
                    elif not mocap_alive:
                        to_manual(f"MOCAP LOST (age {age:.2f}s) -> LAND", land=True)
                    elif abs(s.get("roll") or 0) > MAX_TILT_ABORT or abs(s.get("pitch") or 0) > MAX_TILT_ABORT:
                        to_manual("TILT TOO LARGE -> LAND", land=True)
                    elif not mocap_fresh:
                        # short dropout: coast level at the hover estimate, integrators paused
                        coasting = True
                        thr = int(clamp(round(ctl.hover + ctl.i_h), 0, max_thr))
                    elif (math.hypot(pos[0] - ctl.target[0], pos[2] - ctl.target[2]) > BOX_M
                          or pos[1] > MAX_HEIGHT_M):
                        to_manual("LEFT THE BOX -> LAND", land=True)
                    else:
                        (rol_cmd, pit_cmd, yaw_cmd, thr), dbg = ctl.update(pos, vel, heading, dt, max_thr)
                        if t_hold is not None and now - t_hold > 2.0:      # learn hover after the transient
                            hold_thr_sum += thr
                            hold_thr_n += 1
                if mode == "MANUAL":
                    for axis in steer:
                        if now >= steer[axis][1]:
                            steer[axis][0] = 0
                    rol_cmd, pit_cmd = steer["rol"][0], steer["pit"][0]
                if state != 1:                       # only ever command while ARMED
                    if mode in ("HOLD", "TAKEOFF"):
                        to_manual("drone no longer ARMED")
                    thr = rol_cmd = pit_cmd = yaw_cmd = 0
                    steer = {"pit": [0, 0.0], "rol": [0, 0.0]}
                link.set_sticks(rol=rol_cmd, pit=pit_cmd, yaw=yaw_cmd, thr=thr)

                s = snap["state"] or {}
                motors = s.get("motors") or [None] * 4
                tgt = ctl.target if mode == "HOLD" else [None] * 3
                log.writerow({
                    "t": f"{now - t0:.3f}", "mode": mode + (":" + seq.phase + ("-WAIT" if seq.waiting else "") if mode == "TAKEOFF"
                                    else ":COAST" if coasting else ""), "keys": " ".join(pressed),
                    "state": STATE_NAMES.get(state, "--"), "mocap_age": f"{age:.3f}" if body else "",
                    "x": pos[0] if pos else "", "y_up": pos[1] if pos else "", "z": pos[2] if pos else "",
                    "vx": vel[0] if vel else "", "vy": vel[1] if vel else "", "vz": vel[2] if vel else "",
                    "heading": heading if heading is not None else "",
                    "tx": tgt[0], "ty": tgt[1], "tz": tgt[2],
                    "e_fwd": dbg.get("e_fwd"), "e_right": dbg.get("e_right"), "e_h": dbg.get("eh"),
                    "e_psi": dbg.get("e_psi"), "roll_cmd": rol_cmd, "pitch_cmd": pit_cmd,
                    "yaw_cmd": yaw_cmd, "thr_cmd": thr, "roll": s.get("roll"), "pitch": s.get("pitch"),
                    "imu_tilt": (f"{math.hypot(s['roll'], s['pitch']):.2f}"
                                 if s.get("roll") is not None and s.get("pitch") is not None else ""),
                    "m_tilt": f"{m_tilt:.2f}" if m_tilt is not None else "",
                    "m1": motors[0], "m2": motors[1], "m3": motors[2], "m4": motors[3],
                    "bat_v": s.get("battery_v"), "note": note})

                st = STATE_NAMES.get(state, "--")
                if mode == "HOLD" and coasting:
                    info = f"mocap gap {age:.2f}s - coasting level at thr {thr}"
                elif mode == "HOLD" and dbg:
                    info = (f"err fwd {dbg['e_fwd']:+.2f} right {dbg['e_right']:+.2f} up {dbg['eh']:+.2f} m "
                            f"hdg {dbg['e_psi']:+4.0f}° | tilt cmd p{dbg['pitch_deg']:+.1f} r{dbg['roll_deg']:+.1f}°")
                elif mode == "TAKEOFF":
                    info = f"take-off {seq.phase} | height {pos[1] if pos else 0:.2f} m (ground {seq.ground_h:.2f})"
                elif pos:
                    info = f"mocap x {pos[0]:+.2f} z {pos[2]:+.2f} h {pos[1]:.2f} m hdg {heading or 0:+.0f}° {rate}Hz"
                else:
                    info = "mocap: no data yet"
                r_imu, p_imu = s.get("roll"), s.get("pitch")
                if r_imu is None or p_imu is None:
                    imu = "IMU --"
                else:
                    lvl = "LEVEL" if max(abs(r_imu), abs(p_imu)) <= LEVEL_OK_DEG else "NOT LEVEL"
                    imu = f"IMU r{r_imu:+5.1f} p{p_imu:+5.1f}° {lvl}"
                # mocap's own tilt of the rigid body (meaningful if the body was defined sitting level)
                imu += f" | MOCAP tilt {m_tilt:4.1f}°" if m_tilt is not None else " | MOCAP tilt --"
                sys.stdout.write(f"\r[{mode:<7}|{st:<8}] THR {thr:3d} | {info} | {imu} | "
                                 f"BAT {s.get('battery_v') or 0:.2f}V" + (f"  << {note}" if note else "") + "\x1b[K")
                sys.stdout.flush()
                time.sleep(max(0.0, LOOP_S - (time.monotonic() - now)))
    except KeyboardInterrupt:
        pass
    finally:
        kill(link)
        print("\nKILL sent, disconnecting.")
        time.sleep(0.4)
        link.stop()
        mocap.stop()
        f.close()
        print(f"mocap gaps > {MOCAP_FRESH_S} s while armed: {gap_count}"
              + (f", longest {gap_max:.2f} s" if gap_count else ""))
        if hold_thr_n * LOOP_S >= HOVER_LEARN_MIN_S:
            learned = hold_thr_sum / hold_thr_n
            save_hover(learned)
            print(f"hover throttle learned: {learned:.1f} (saved to {HOVER_FILE.name}, used next time)")
        print(f"log: {log_path}")


if __name__ == "__main__":
    main()
