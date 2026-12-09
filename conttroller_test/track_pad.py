#!/usr/bin/env python3
"""
Take off, follow the `landing_pad` rigid body (the pad on the buggy) and LAND on it -
but only while the pad is moving SAFELY. Mocap only.

    .venv/bin/python conttroller_test/track_pad.py
    .venv/bin/python conttroller_test/track_pad.py --height 0.8 --decide-after 10 --manual-land

State machine:
  WAIT     on the ground. e = arm, t = start (needs fresh drone + pad mocap)
           c = calibrate the pad contact height (drone sitting ON the pad, motors off)
  TAKEOFF  spin-up + burst (mocap_hold.TakeoffSequence) -> hold at 0.5 m over the take-off spot
  HOVER    hold there; once at height, wait --hover-s (1 s)
  TRANSIT  glide to --height above the pad (<= 0.3 m/s sideways, 0.2 m/s up/down)
  TRACK    follow the pad at --height. LANDING GATE: airborne >= --decide-after s (10),
           drone over the pad (< 8 cm), pad SAFE for --safe-hold s (2) -> DESCEND
           (automatic; with --manual-land press g)
  DESCEND  follow the pad down at --descent m/s. The pad turns UNSAFE, or the drone gets
           > 10 cm off the pad -> ABORT
  ABORT    climb back to --height over the pad -> TRACK -> retry (up to --max-attempts)
  COMMIT   below --commit-h (0.20 m) above the pad the drone is BLIND, like the camera up
           close: it follows the pad path predicted at the commit moment and cannot abort.
           Touchdown on the pad -> KILL (motors off). Missed the pad -> climb (ABORT).
  MANUAL   you fly (m from any flight state); h = back to the mission (HOVER here)

Position control (default --ctl kf): track_ctl.TrackController - Kalman filter on the mocap
frames + a predictor over the drone's ~0.35 s command delay + PID with disturbance
cancellation and pad-velocity feed-forward. Gains tuned in sim/pad_sim.py on a plant fitted
to the real logs. The lean it learns is saved to lean_trim.json and loaded at the next
take-off (less drift right after lift-off). --ctl classic = the old mocap_hold controller.

Pad SAFE = over the last 1 s: turning < 8 deg/s, travel direction bends < 15 deg, speed
changes < 0.15 m/s^2, straight-line fit residual < 2.5 cm, speed < 0.25 m/s, data fresh.

Keys:
  e  ARM          t  START (take off)      space  KILL     l  LAND (firmware)    q  kill and quit
  c  (WAIT) save the pad contact height: drone resting on the pad
  g  land now (TRACK, once the gate is met; also resets the attempt count)
  up/down        height above the pad +/-0.1 m (in flight) / throttle +/-1 (MANUAL)
  p              pause / resume tracking (holds where it is)
  m              MANUAL (throttle = hover estimate)       h  resume the mission from MANUAL
  w/s a/d        tilt nudges in MANUAL

Pad lost (no data for PAD_FRESH_S): the drone keeps holding its current target (aborts a descent).
Drone mocap gaps / tilt / box / ceiling failsafes are the same as mocap_hold.py.
Every run is logged to conttroller_test/logs/track_<time>.csv.
"""

import argparse
import collections
import csv
import json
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
from mocap_hold import HoldController, TakeoffSequence, clamp, wrap180
import track_ctl
from track_ctl import TrackController

DEFAULT_PAD_TOPIC = "rb/landingpad2"
HEIGHT_ABOVE_PAD = 0.8   # m, drone above its resting height on the pad
TAKEOFF_H = 0.5          # first hold height above the take-off spot
HOVER_S = 1.0
HOVER_READY_DH = 0.10    # within this of the take-off height = "at height"
MOVE_THRESHOLD = 0.25    # m: target this far behind the goal (pad jumped) -> TRANSIT again
V_XY = 0.30              # m/s glide speed of the target, sideways (on top of the pad's own motion)
V_Z = 0.20               # m/s glide speed of the target, up/down
ARRIVE_M = 0.12          # drone within this of the goal ...
ARRIVE_V = 0.15          # ... and slower than this -> TRACK
GOAL_MIN_H, GOAL_MAX_H = 0.4, 1.8
HEIGHT_MIN, HEIGHT_MAX = 0.3, 1.6   # allowed --height / up-down adjustments
MAX_HEIGHT_ABORT = 2.1   # drone above this -> LAND
RADIUS = 2.5             # goal kept within this of the take-off point
PAD_FRESH_S = 0.3
LOG_DIR = Path(__file__).with_name("logs")

# ---- landing
DECIDE_AFTER_S = 10.0    # no landing decision before the drone has been airborne this long
SAFE_HOLD_S = 2.0        # pad SAFE continuously this long before a descent starts
V_DESCEND = 0.15         # m/s
V_CLIMB = 0.30           # m/s back up after an abort
COMMIT_H = 0.20          # m above the pad: below this the drone is blind (camera emulation)
MAX_ATTEMPTS = 3
OVER_PAD_M = 0.08        # gate: drone within this of the pad centre (horizontal) ...
OVER_PAD_V = 0.10        # ... and moving with it (relative speed below this, m/s)
ABORT_OFF_M = 0.10       # DESCEND: drone further than this from the pad centre -> ABORT
LAND_PUSH = 0.08         # m: final target this far BELOW the resting height (press onto the pad)
TOUCH_DH = 0.08          # m above the resting height ... (flight 005758: ground effect held the drone
                         # 3-6 cm over the pad for 5 s with throttle below hover; cutting from <8 cm is a short drop)
TOUCH_V = 0.05           # ... and not descending faster than this (stalled / bobbing) ...
TOUCH_S = 0.20           # ... for this long = touched down -> KILL
SETTLE_S = 1.0           # gate: drone continuously within OVER_PAD_M of the pad centre this long
COMMIT_TIMEOUT_S = 5.0   # no touchdown by then -> missed
PAD_RADIUS = 0.12        # m: touchdown counted ON the pad within this of its centre
CALIB_NEAR_M = 0.25      # c: drone must be within this of the pad centre (horizontal)
PAD_CONTACT_FILE = Path(__file__).with_name("pad_contact.json")

# ---- pad safety monitor (all overridable from the command line)
PAD_WINDOW_S = 1.0
MAX_PAD_SPEED = 0.25     # m/s
MAX_PAD_YAW_RATE = 8.0   # deg/s
MAX_PAD_TURN = 15.0      # deg change of travel direction across the window
DUP_FRAME_S = 0.004      # samples closer than this = the same mocap frame (120 Hz = 8.3 ms apart)
MIN_MOVE_SPEED = 0.03    # m/s: below this the travel direction is meaningless (not checked)
MAX_PAD_ACCEL = 0.15     # m/s^2
MAX_PAD_RESID = 0.025    # m RMS off the constant-velocity fit

FLYING = ("HOVER", "TRANSIT", "TRACK", "DESCEND", "ABORT", "COMMIT")


def load_pad_contact():
    try:
        return float(json.loads(PAD_CONTACT_FILE.read_text())["contact_m"])
    except (OSError, ValueError, KeyError, TypeError):
        return None


def save_pad_contact(m):
    PAD_CONTACT_FILE.write_text(json.dumps({"contact_m": round(m, 4)}) + "\n")


def linfit(ts, vs):
    """Least-squares line. Returns (slope, mean t, mean v)."""
    n = len(ts)
    tm, vm = sum(ts) / n, sum(vs) / n
    stt = sum((t - tm) ** 2 for t in ts)
    if stt <= 0:
        return 0.0, tm, vm
    return sum((t - tm) * (v - vm) for t, v in zip(ts, vs)) / stt, tm, vm


class PadMonitor:
    """Is the pad moving predictably enough to land on? Keeps ~1 s of pad mocap samples
    and judges them. evaluate() -> (safe, reason, metrics)."""

    def __init__(self, window=PAD_WINDOW_S, max_speed=MAX_PAD_SPEED, max_yaw_rate=MAX_PAD_YAW_RATE,
                 max_turn=MAX_PAD_TURN, max_accel=MAX_PAD_ACCEL, max_resid=MAX_PAD_RESID,
                 stale_s=PAD_FRESH_S, min_move_speed=MIN_MOVE_SPEED):
        self.window, self.max_speed, self.max_yaw_rate = window, max_speed, max_yaw_rate
        self.max_turn, self.max_accel, self.max_resid = max_turn, max_accel, max_resid
        self.stale_s, self.min_move_speed = stale_s, min_move_speed
        self.samples = collections.deque()

    def add(self, t, pos, heading):
        """t = when the sample was measured (s, same clock as evaluate's now)."""
        if self.samples and t <= self.samples[-1][0] + DUP_FRAME_S:
            return                                            # same mocap frame read again (or older)
        self.samples.append((t, pos[0], pos[2], heading))
        while self.samples and self.samples[0][0] < t - self.window:
            self.samples.popleft()

    def evaluate(self, now):
        m = {"vel": (0.0, 0.0), "speed": None, "yaw_rate": None, "turn": None, "accel": None, "resid": None}
        s = list(self.samples)
        if not s or now - s[-1][0] > self.stale_s:
            return False, "pad lost", m
        if len(s) < 10 or s[-1][0] - s[0][0] < 0.7 * self.window:
            return False, "pad history filling", m
        t_end = s[-1][0]
        ts = [p[0] - t_end for p in s]
        xs, zs = [p[1] for p in s], [p[2] for p in s]
        vx, tm, xm = linfit(ts, xs)
        vz, _, zm = linfit(ts, zs)
        m["vel"] = (vx, vz)
        m["speed"] = speed = math.hypot(vx, vz)
        m["resid"] = resid = math.sqrt(sum((x - xm - vx * (t - tm)) ** 2 + (z - zm - vz * (t - tm)) ** 2
                                           for t, x, z in zip(ts, xs, zs)) / len(ts))
        # acceleration / bending: velocity of the first half vs the second half of the window
        half = (ts[0] + ts[-1]) / 2
        a = [i for i, t in enumerate(ts) if t < half]
        b = [i for i, t in enumerate(ts) if t >= half]
        if len(a) >= 5 and len(b) >= 5:
            v1x, t1, _ = linfit([ts[i] for i in a], [xs[i] for i in a])
            v1z, _, _ = linfit([ts[i] for i in a], [zs[i] for i in a])
            v2x, t2, _ = linfit([ts[i] for i in b], [xs[i] for i in b])
            v2z, _, _ = linfit([ts[i] for i in b], [zs[i] for i in b])
            if t2 > t1:
                m["accel"] = math.hypot(v2x - v1x, v2z - v1z) / (t2 - t1)
            if min(math.hypot(v1x, v1z), math.hypot(v2x, v2z)) > self.min_move_speed:
                m["turn"] = abs(wrap180(math.degrees(math.atan2(v2x, v2z) - math.atan2(v1x, v1z))))
        hs = [p[3] for p in s if p[3] is not None]
        if len(hs) >= 10:
            th = [ts[i] for i, p in enumerate(s) if p[3] is not None]
            un = [hs[0]]
            for h in hs[1:]:
                un.append(un[-1] + wrap180(h - un[-1]))
            m["yaw_rate"] = abs(linfit(th, un)[0])

        if speed > self.max_speed:
            return False, f"too fast {speed:.2f} m/s", m
        if m["yaw_rate"] is not None and m["yaw_rate"] > self.max_yaw_rate:
            return False, f"turning {m['yaw_rate']:.0f} deg/s", m
        if m["turn"] is not None and m["turn"] > self.max_turn:
            return False, f"path bending {m['turn']:.0f} deg", m
        if m["accel"] is not None and m["accel"] > self.max_accel:
            return False, f"speed changing {m['accel']:.2f} m/s^2", m
        if resid > self.max_resid:
            return False, f"erratic (off straight line {resid * 100:.1f} cm)", m
        return True, "", m


class PadMission:
    """HOVER -> TRANSIT -> TRACK -> DESCEND -> COMMIT -> LANDED (ABORT -> TRACK on unsafe).
    Moves ctl.target / ctl.target_vel; the HoldController does the flying. Pure logic,
    so tests can drive it."""

    def __init__(self, ctl, height=HEIGHT_ABOVE_PAD, move_threshold=MOVE_THRESHOLD,
                 radius=RADIUS, hover_s=HOVER_S, monitor=None, contact=None,
                 decide_after=DECIDE_AFTER_S, safe_hold=SAFE_HOLD_S, descent=V_DESCEND,
                 commit_h=COMMIT_H, max_attempts=MAX_ATTEMPTS, auto_land=True, pad_radius=PAD_RADIUS):
        self.ctl = ctl
        self.height, self.move_threshold, self.radius, self.hover_s = height, move_threshold, radius, hover_s
        self.monitor = monitor or PadMonitor()
        self.contact = contact
        self.decide_after, self.safe_hold, self.descent = decide_after, safe_hold, descent
        self.commit_h, self.max_attempts, self.auto_land = commit_h, max_attempts, auto_land
        self.pad_radius = pad_radius
        self.state = "WAIT"
        self.paused = False
        self.goal = None
        self.note = ""
        self.event = ""          # set for one update when something worth printing happened
        self.t_airborne = None
        self.attempts = 0
        self.land_request = False
        self.gate_why = ""
        self.t_safe = None
        self.pad_eval = (False, "no pad yet", {"vel": (0.0, 0.0)})
        self.commit = None       # (x0, z0, vx, vz, t0, rest_h) frozen at the commit moment
        self.t_touch = None
        self.t_over = None
        self.land_err = None
        self.last_abort = ""
        self.last_rest = None    # latest known resting height on the pad (climb target if the pad is lost)

    # ---- helpers
    def rest_h(self, pad):
        """Drone mocap height when sitting on the pad."""
        return pad[1] + (self.contact or 0.0)

    def climb_h(self):
        """Tracking height over the last known pad (or the current target if never seen)."""
        if self.last_rest is None:
            return self.ctl.target[1]
        return clamp(self.last_rest + self.height, GOAL_MIN_H, GOAL_MAX_H)

    def start_hold(self, now, home_pos):
        """Called when the drone is airborne and the HoldController is engaged."""
        self.state = "HOVER"
        self.home = (home_pos[0], home_pos[2])
        self.t_ready = None
        self.goal = None
        if self.t_airborne is None:
            self.t_airborne = now

    def goal_from_pad(self, pad):
        gx, gz = pad[0], pad[2]
        dx, dz = gx - self.home[0], gz - self.home[1]
        d = math.hypot(dx, dz)
        self.note = ""
        if d > self.radius:                                   # stay near the take-off point
            gx, gz = self.home[0] + dx / d * self.radius, self.home[1] + dz / d * self.radius
            self.note = f"pad {d:.1f} m away: holding at the {self.radius} m limit"
        return [gx, clamp(self.rest_h(pad) + self.height, GOAL_MIN_H, GOAL_MAX_H), gz]

    def change_height(self, d):
        self.height = clamp(round(self.height + d, 2), HEIGHT_MIN, HEIGHT_MAX)
        if self.state == "TRACK":                             # glide to the new height
            self.state = "TRANSIT"

    def check_pad(self, now):
        """Run every loop: judge the pad, keep the 'safe since' clock."""
        safe, why, m = self.monitor.evaluate(now)
        self.pad_eval = (safe, why, m)
        self.t_safe = (self.t_safe or now) if safe else None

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

    def _follow_xz(self, dt, gx, gz, fvx, fvz):
        """Target onto (gx, gz) moving with velocity (fvx, fvz) (feed-forward), catching up
        at <= V_XY. Sets target_vel x/z."""
        t = self.ctl.target
        t[0] += fvx * dt
        t[2] += fvz * dt
        dx, dz = gx - t[0], gz - t[2]
        d = math.hypot(dx, dz)
        if d <= V_XY * dt:
            t[0], t[2], vx, vz = gx, gz, fvx, fvz
        else:
            t[0] += dx / d * V_XY * dt
            t[2] += dz / d * V_XY * dt
            vx, vz = fvx + dx / d * V_XY, fvz + dz / d * V_XY
        self.ctl.target_vel[0], self.ctl.target_vel[2] = vx, vz

    def _move_h(self, dt, gy, rate):
        """Target height toward gy at rate (m/s). Returns True once there."""
        t = self.ctl.target
        dh = gy - t[1]
        if abs(dh) <= rate * dt:
            t[1] = gy
            self.ctl.target_vel[1] = 0.0
            return True
        t[1] += math.copysign(rate * dt, dh)
        self.ctl.target_vel[1] = math.copysign(rate, dh)
        return False

    def gate(self, now, pos, vel, pad):
        """Why a landing may not start now ('' = it may)."""
        if self.contact is None:
            return "pad contact not calibrated (c in WAIT)"
        if self.state != "TRACK":
            return "not tracking the pad"
        air = 0.0 if self.t_airborne is None else now - self.t_airborne
        if air < self.decide_after:
            return f"airborne {air:.0f}/{self.decide_after:.0f} s"
        safe, why, m = self.pad_eval
        if not safe:
            return f"pad UNSAFE: {why}"
        if now - self.t_safe < self.safe_hold:
            return f"pad safe {now - self.t_safe:.1f}/{self.safe_hold:.1f} s"
        off = math.hypot(pos[0] - pad[0], pos[2] - pad[2])
        if off > OVER_PAD_M:
            return f"{off * 100:.0f} cm off the pad centre"
        if self.t_over is None or now - self.t_over < SETTLE_S:
            return f"settling over the pad {0.0 if self.t_over is None else now - self.t_over:.1f}/{SETTLE_S:.1f} s"
        rel = math.hypot(vel[0] - m["vel"][0], vel[2] - m["vel"][1])
        if rel > OVER_PAD_V:
            return f"not moving with the pad ({rel:.2f} m/s)"
        return ""

    def _abort(self, why):
        self.state = "ABORT"
        self.last_abort = why
        self.t_safe = None                                    # pad must prove itself safe again
        self.t_touch = None
        self.commit = None
        self.event = f"LANDING ABORTED (attempt {self.attempts}): {why} -> climbing back"

    # ---- main step
    def update(self, now, dt, pos, vel, pad, pad_fresh, pad_vel=(0.0, 0.0, 0.0)):
        self.ctl.target_vel = [0.0, 0.0, 0.0]
        self.event = ""
        tracking = pad_fresh and not self.paused
        if pad_fresh:
            self.last_rest = self.rest_h(pad)
        st = self.state
        if st == "HOVER":
            if abs(self.ctl.target[1] - pos[1]) < HOVER_READY_DH:
                self.t_ready = self.t_ready or now
                if now - self.t_ready >= self.hover_s and tracking:
                    self.state = "TRANSIT"
            else:
                self.t_ready = None
        elif st == "TRANSIT":
            if tracking:                                      # pad lost / paused: target stays put
                self.goal = self.goal_from_pad(pad)
                at_goal = self._glide(dt)
                err = math.dist(pos, self.goal)
                speed = math.hypot(pad_vel[0] - vel[0], pad_vel[1] - vel[1], pad_vel[2] - vel[2])
                if at_goal and err < ARRIVE_M and speed < ARRIVE_V:
                    self.state = "TRACK"
        elif st == "TRACK":
            self.gate_why = "pad lost" if not pad_fresh else "paused" if self.paused else ""
            over = pad is not None and math.hypot(pos[0] - pad[0], pos[2] - pad[2]) <= OVER_PAD_M
            self.t_over = (now if self.t_over is None else self.t_over) if over else None
            if tracking:
                self.goal = self.goal_from_pad(pad)
                if math.hypot(self.goal[0] - self.ctl.target[0], self.goal[2] - self.ctl.target[2]) > self.move_threshold:
                    self.state = "TRANSIT"                    # pad jumped: glide again
                else:
                    self._follow_xz(dt, self.goal[0], self.goal[2], pad_vel[0], pad_vel[2])
                    self._move_h(dt, self.goal[1], V_Z)
                    self.gate_why = self.gate(now, pos, vel, pad)
                    want = self.land_request or (self.auto_land and self.attempts < self.max_attempts)
                    if not self.gate_why and want:
                        self.attempts += 1
                        self.land_request = False
                        self.state = "DESCEND"
                        self.event = (f"LANDING attempt {self.attempts}: pad safe for "
                                      f"{now - self.t_safe:.1f} s -> descending")
                    elif not self.gate_why:
                        self.gate_why = "ready: g = land"
        elif st == "DESCEND":
            safe, why, _m = self.pad_eval
            if not pad_fresh:
                self._abort("pad lost")
            elif not safe:
                self._abort(f"pad unsafe: {why}")
            elif math.hypot(pos[0] - pad[0], pos[2] - pad[2]) > ABORT_OFF_M:
                self._abort(f"drone {math.hypot(pos[0] - pad[0], pos[2] - pad[2]) * 100:.0f} cm off the pad")
            else:
                rest = self.rest_h(pad)
                self.goal = [pad[0], rest - LAND_PUSH, pad[2]]
                self._follow_xz(dt, pad[0], pad[2], pad_vel[0], pad_vel[2])
                self._move_h(dt, self.goal[1], self.descent)
                if pos[1] - rest <= self.commit_h:
                    vx, vz = self.pad_eval[2]["vel"]
                    self.commit = (pad[0], pad[2], vx, vz, now, rest)
                    self.t_touch = None
                    self.state = "COMMIT"
                    self.event = (f"COMMIT at {pos[1] - rest:.2f} m above the pad: blind, following the "
                                  f"predicted pad path ({vx:+.2f}, {vz:+.2f} m/s)")
        elif st == "COMMIT":
            x0, z0, vx, vz, t0, rest = self.commit
            tc = now - t0
            px, pz = x0 + vx * tc, z0 + vz * tc                # prediction only: live pad data NOT used
            self.goal = [px, rest - LAND_PUSH, pz]
            self._follow_xz(dt, px, pz, vx, vz)
            self._move_h(dt, self.goal[1], self.descent)
            h = pos[1] - rest
            if h < TOUCH_DH and vel[1] > -TOUCH_V:     # low and no longer sinking (on the pad / ground effect)
                self.t_touch = self.t_touch or now
            else:
                self.t_touch = None
            touched = self.t_touch is not None and now - self.t_touch >= TOUCH_S
            if touched or tc > COMMIT_TIMEOUT_S:
                # judged with the real pad position (evaluation only - it didn't steer)
                err = math.hypot(pos[0] - pad[0], pos[2] - pad[2]) if pad is not None else None
                self.land_err = err
                if touched and err is not None and err <= self.pad_radius:
                    self.state = "LANDED"
                    self.event = f"TOUCHDOWN on the pad, {err * 100:.1f} cm from centre -> KILL"
                else:
                    where = f"{err * 100:.0f} cm from centre" if err is not None else "pad not visible"
                    self._abort(f"MISSED the pad ({where})" if touched else f"no touchdown in {COMMIT_TIMEOUT_S:.0f} s")
        elif st == "ABORT":
            if tracking:
                self.goal = self.goal_from_pad(pad)
                self._follow_xz(dt, self.goal[0], self.goal[2], pad_vel[0], pad_vel[2])
            gy = self.climb_h()                               # never the old landing target
            if self._move_h(dt, gy, V_CLIMB) and abs(pos[1] - gy) < 0.10:
                self.state = "TRACK"
                self.t_safe = None
                left = self.max_attempts - self.attempts
                self.event = (f"back over the pad: retry when safe ({left} attempt{'s' if left != 1 else ''} left)"
                              if left > 0 else "back over the pad: no attempts left (g = try again)")
        return self.state


FIELDS = ["t", "state", "keys", "armed", "drone_age", "x", "y_up", "z", "vx", "vy", "vz", "heading",
          "kf_vx", "kf_vz", "lean_fwd", "lean_right", "e_fwd", "e_right",
          "tx", "ty", "tz", "tvx", "tvy", "tvz", "gx", "gy", "gz", "pad_x", "pad_y", "pad_z", "pad_heading",
          "pad_age", "pad_safe", "pad_why", "pad_speed", "pad_yaw_rate", "pad_turn", "pad_accel", "pad_resid",
          "safe_for", "airborne_s", "h_above_pad", "off_pad", "attempt", "gate", "land_err",
          "height_above_pad", "roll_cmd", "pitch_cmd", "yaw_cmd", "thr_cmd", "roll", "pitch",
          "m1", "m2", "m3", "m4", "bat_v", "note"]


def _f(v, fmt="{:.3f}"):
    return "" if v is None else fmt.format(v)


def lean_deg(a):
    """Disturbance acceleration (m/s^2) -> the equivalent lean in degrees (None stays None)."""
    return None if a is None else math.degrees(math.atan(a / track_ctl.G))


def main():
    ap = argparse.ArgumentParser(description="Follow the landing pad and land on it when it is safe")
    ap.add_argument("--height", type=float, default=HEIGHT_ABOVE_PAD, help="m above the pad (resting height)")
    ap.add_argument("--move-threshold", type=float, default=MOVE_THRESHOLD)
    ap.add_argument("--hover-s", type=float, default=HOVER_S)
    ap.add_argument("--radius", type=float, default=RADIUS)
    ap.add_argument("--max-thr", type=int, default=100)
    ap.add_argument("--hover-thr", type=int, default=None)
    ap.add_argument("--burst", type=int, default=mh.BURST)
    ap.add_argument("--nudge", type=int, default=25)
    ap.add_argument("--broker", default=DEFAULT_BROKER)
    ap.add_argument("--mqtt-port", type=int, default=DEFAULT_PORT)
    ap.add_argument("--topic", default=DEFAULT_TOPIC, help="drone rigid body")
    ap.add_argument("--pad-topic", default=DEFAULT_PAD_TOPIC, help="landing pad rigid body")
    ap.add_argument("--client-id", default="drone545_track")
    ap.add_argument("--ble-name", default="pyDrone")
    ap.add_argument("--ctl", choices=("kf", "classic"), default="kf",
                    help="kf = track_ctl.TrackController (Kalman + delay predictor, default); classic = mocap_hold")
    ap.add_argument("--gain-scale", type=float, default=1.0,
                    help="kf controller: multiply its PID gains (0.7 = softer, if it shakes; 0.5-1.2)")
    # landing
    ap.add_argument("--decide-after", type=float, default=DECIDE_AFTER_S, help="s airborne before landing")
    ap.add_argument("--safe-hold", type=float, default=SAFE_HOLD_S, help="s the pad must be safe first")
    ap.add_argument("--descent", type=float, default=V_DESCEND, help="m/s")
    ap.add_argument("--commit-h", type=float, default=COMMIT_H, help="m above the pad: blind below this")
    ap.add_argument("--max-attempts", type=int, default=MAX_ATTEMPTS)
    ap.add_argument("--manual-land", action="store_true", help="never land by itself: g starts a landing")
    ap.add_argument("--pad-contact", type=float, default=None,
                    help=f"drone height - pad height when resting on it (default: {PAD_CONTACT_FILE.name})")
    ap.add_argument("--pad-radius", type=float, default=PAD_RADIUS, help="m: touchdown within this = on the pad")
    # pad safety thresholds
    ap.add_argument("--max-pad-speed", type=float, default=MAX_PAD_SPEED)
    ap.add_argument("--max-pad-yaw-rate", type=float, default=MAX_PAD_YAW_RATE)
    ap.add_argument("--max-pad-turn", type=float, default=MAX_PAD_TURN)
    ap.add_argument("--max-pad-accel", type=float, default=MAX_PAD_ACCEL)
    ap.add_argument("--max-pad-resid", type=float, default=MAX_PAD_RESID)
    args = ap.parse_args()
    if "://" in args.broker:
        args.broker = args.broker.split("://", 1)[1].rstrip("/")
    max_thr = clamp(args.max_thr, 0, 100)
    hover_thr = args.hover_thr if args.hover_thr is not None else mh.load_hover()
    height = clamp(args.height, HEIGHT_MIN, HEIGHT_MAX)
    hd_off = mh.load_heading_offset()
    contact = args.pad_contact if args.pad_contact is not None else load_pad_contact()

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
    print(f"drone {args.topic} | pad {args.pad_topic} | {height} m above the pad | hover estimate {hover_thr}"
          f" | heading offset {hd_off:+.0f}° | pad contact "
          + (f"{contact:.3f} m" if contact is not None else "NOT CALIBRATED (drone on the pad, c)")
          + f"\nlanding: {'g key' if args.manual_land else 'automatic'} after {args.decide_after:.0f} s airborne,"
            f" pad safe {args.safe_hold:.0f} s, descend {args.descent} m/s, blind below {args.commit_h} m,"
            f" {args.max_attempts} attempts")
    if args.ctl == "kf":
        lt = track_ctl.load_lean_trim()
        print(f"controller: Kalman + delay predictor (track_ctl) | lean trim from "
              f"{track_ctl.LEAN_TRIM_FILE.name if track_ctl.LEAN_TRIM_FILE.exists() else 'none yet'}:"
              f" fwd {lean_deg(lt[0]):+.1f}° right {lean_deg(lt[1]):+.1f}°")
    else:
        print("controller: classic mocap_hold.HoldController")
    if contact is None:
        print("\n  !!! LANDING IS DISABLED: pad contact height not calibrated.\n"
              "  !!! Put the drone ON the pad (disarmed) and press c before take-off.\n")
    print("connecting...")

    LOG_DIR.mkdir(exist_ok=True)
    log_path = LOG_DIR / time.strftime("track_%Y%m%d-%H%M%S.csv")
    f = open(log_path, "w", newline="")
    log = csv.DictWriter(f, fieldnames=FIELDS)
    log.writeheader()

    ctl = (TrackController(scale=clamp(args.gain_scale, 0.5, 1.2)) if args.ctl == "kf"
           else HoldController())
    seq = TakeoffSequence(hover_thr, args.burst, max_thr)
    monitor = PadMonitor(max_speed=args.max_pad_speed, max_yaw_rate=args.max_pad_yaw_rate,
                         max_turn=args.max_pad_turn, max_accel=args.max_pad_accel, max_resid=args.max_pad_resid)
    mission = PadMission(ctl, height, args.move_threshold, args.radius, args.hover_s, monitor=monitor,
                         contact=contact, decide_after=args.decide_after, safe_hold=args.safe_hold,
                         descent=args.descent, commit_h=args.commit_h, max_attempts=args.max_attempts,
                         auto_land=not args.manual_land, pad_radius=args.pad_radius)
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
                    if heading is not None:
                        heading = wrap180(heading + hd_off)   # mocap heading -> drone nose
                else:
                    pos, heading, vel, age = None, None, None, 1e9
                if pad_body:
                    pad, pad_hd, pad_vel, pad_age = pad_body[0], pad_body[1], pad_body[3], pad_body[5]
                    monitor.add(now - pad_age, pad, pad_hd)
                else:
                    pad, pad_hd, pad_vel, pad_age = None, None, (0.0, 0.0, 0.0), 1e9
                mission.check_pad(now)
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
                        elif k == "c":
                            if armed == 1:
                                note = "calibrate refused: disarm first (drone sitting on the pad)"
                            elif not (fresh and pad_fresh):
                                note = "calibrate refused: need fresh drone AND pad mocap"
                            elif math.hypot(pos[0] - pad[0], pos[2] - pad[2]) > CALIB_NEAR_M:
                                note = (f"calibrate refused: drone {math.hypot(pos[0] - pad[0], pos[2] - pad[2]):.2f} m"
                                        f" from the pad centre (put it ON the pad)")
                            else:
                                contact = mission.contact = pos[1] - pad[1]
                                save_pad_contact(contact)
                                note = f"pad contact {contact:+.3f} m saved ({PAD_CONTACT_FILE.name})"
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
                                mission.t_airborne = None
                                mission.attempts = 0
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
                        elif k == "g":
                            if state == "TRACK":
                                mission.land_request = True
                                mission.attempts = 0
                                note = "landing requested (waits for the gate)"
                            else:
                                note = f"g only in TRACK (now {state})"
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
                                ctl.engage(pos, heading, thr, now=now, vel=vel)
                                mission.start_hold(now, pos)
                                state, t_handoff, t_hold = "HOVER", None, now
                                note = "mission resumed (HOVER)"

                rol_cmd = pit_cmd = yaw_cmd = 0
                dbg = {}
                s = snap["state"] or {}
                if state == "TAKEOFF":
                    if armed != 1:
                        abort("drone no longer ARMED")
                    elif not alive:
                        abort(f"MOCAP LOST (age {age:.2f}s)", land=seq.phase != "SPINUP")
                    else:
                        phase, t_thr = seq.update(now, pos[1], vel[1], fresh, dt)
                        if phase == "LIFTOFF":
                            ctl.engage(pos, heading, hover_thr, now=now, vel=vel)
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
                        if hasattr(ctl, "coast"):
                            ctl.coast(now, heading)       # keep the estimator in step (level sticks)
                        thr = int(clamp(round(ctl.hover + ctl.i_h), 0, max_thr))
                    elif math.dist(pos, ctl.target) > mh.BOX_M or pos[1] > MAX_HEIGHT_ABORT:
                        abort("TOO FAR FROM TARGET / TOO HIGH -> LAND", land=True)
                    else:
                        before = mission.state = state
                        state = mission.update(now, dt, pos, vel, pad, pad_fresh, pad_vel)
                        if mission.event:
                            note = mission.event
                        elif state != before:
                            note = {"TRANSIT": "-> flying to the pad" if before == "HOVER" else "pad jumped -> gliding",
                                    "TRACK": "over the pad -> tracking"}.get(state, note)
                        if state == "LANDED":
                            kill(link)                    # on the pad: motors off
                            abort(mission.event)
                            armed = 0
                        else:
                            (rol_cmd, pit_cmd, yaw_cmd, thr), dbg = ctl.update(pos, vel, heading, dt, max_thr,
                                                                               now=now, age=age)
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
                g, tv = mission.goal, ctl.target_vel if flying else [None] * 3
                safe, why, pm = mission.pad_eval
                safe_for = now - mission.t_safe if mission.t_safe is not None else None
                air = now - mission.t_airborne if flying and mission.t_airborne is not None else None
                h_pad = pos[1] - mission.rest_h(pad) if pos and pad else None
                off = math.hypot(pos[0] - pad[0], pos[2] - pad[2]) if pos and pad else None
                log.writerow({
                    "t": f"{now - t0:.3f}", "keys": " ".join(pressed), "armed": STATE_NAMES.get(armed, "--"),
                    "state": state + (":" + seq.phase if state == "TAKEOFF" else ":COAST" if coasting else
                                      ":PAUSED" if flying and mission.paused else ""),
                    "drone_age": f"{age:.3f}" if body else "",
                    "x": pos[0] if pos else "", "y_up": pos[1] if pos else "", "z": pos[2] if pos else "",
                    "vx": vel[0] if vel else "", "vy": vel[1] if vel else "", "vz": vel[2] if vel else "",
                    "heading": heading if heading is not None else "",
                    "kf_vx": _f(dbg.get("kf_vx"), "{:.4f}"), "kf_vz": _f(dbg.get("kf_vz"), "{:.4f}"),
                    "lean_fwd": _f(lean_deg(dbg.get("d_fwd")), "{:.2f}"),
                    "lean_right": _f(lean_deg(dbg.get("d_right")), "{:.2f}"),
                    "e_fwd": _f(dbg.get("e_fwd"), "{:.4f}"), "e_right": _f(dbg.get("e_right"), "{:.4f}"),
                    "tx": ctl.target[0] if flying else "", "ty": ctl.target[1] if flying else "",
                    "tz": ctl.target[2] if flying else "", "tvx": tv[0], "tvy": tv[1], "tvz": tv[2],
                    "gx": g[0] if flying and g else "", "gy": g[1] if flying and g else "",
                    "gz": g[2] if flying and g else "",
                    "pad_x": pad[0] if pad else "", "pad_y": pad[1] if pad else "", "pad_z": pad[2] if pad else "",
                    "pad_heading": _f(pad_hd, "{:.2f}"), "pad_age": f"{pad_age:.3f}" if pad else "",
                    "pad_safe": int(safe), "pad_why": why, "pad_speed": _f(pm.get("speed")),
                    "pad_yaw_rate": _f(pm.get("yaw_rate"), "{:.2f}"), "pad_turn": _f(pm.get("turn"), "{:.1f}"),
                    "pad_accel": _f(pm.get("accel")), "pad_resid": _f(pm.get("resid"), "{:.4f}"),
                    "safe_for": _f(safe_for, "{:.2f}"), "airborne_s": _f(air, "{:.2f}"),
                    "h_above_pad": _f(h_pad), "off_pad": _f(off), "attempt": mission.attempts,
                    "gate": mission.gate_why if state == "TRACK" else "", "land_err": _f(mission.land_err, "{:.4f}"),
                    "height_above_pad": mission.height, "roll_cmd": rol_cmd, "pitch_cmd": pit_cmd,
                    "yaw_cmd": yaw_cmd, "thr_cmd": thr, "roll": s.get("roll"), "pitch": s.get("pitch"),
                    "m1": motors[0], "m2": motors[1], "m3": motors[2], "m4": motors[3],
                    "bat_v": s.get("battery_v"), "note": note or mission.note})

                pad_txt = ("PAD SAFE" + (f" {safe_for:.1f}s" if safe_for is not None else "") if safe
                           else f"PAD UNSAFE: {why}")
                if flying and fresh:
                    info = f"err {math.dist(pos, ctl.target):.2f} m"
                    if "d_fwd" in dbg:
                        info += f" lean f{lean_deg(dbg['d_fwd']):+.1f} r{lean_deg(dbg['d_right']):+.1f}°"
                    if h_pad is not None:
                        info += f" | {h_pad:.2f} m above pad, {off * 100:.0f} cm off"
                    if state == "TRACK":
                        info += f" | land: {mission.gate_why or 'GO'}"
                    elif state == "TRANSIT" and g:
                        info += f" | {math.dist(pos, g):.2f} m to goal"
                elif coasting:
                    info = f"mocap gap {age:.2f}s - coasting"
                elif state == "WAIT" and pos and pad:
                    info = f"drone h {pos[1]:.2f} m | on-pad dh {pos[1] - pad[1]:+.3f} m (c saves when on the pad)"
                elif pos:
                    info = f"drone h {pos[1]:.2f} m"
                else:
                    info = "no drone mocap yet"
                sys.stdout.write(f"\r[{state:<7}|{STATE_NAMES.get(armed, '--'):<8}] THR {thr:3d} | {info} | "
                                 f"{pad_txt} | try {mission.attempts}/{mission.max_attempts} | "
                                 f"BAT {s.get('battery_v') or 0:.2f}V"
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
        if mission.land_err is not None:
            print(f"landing attempts {mission.attempts}, last touchdown {mission.land_err * 100:.1f} cm from the pad centre"
                  + (f" | last abort: {mission.last_abort}" if mission.last_abort else ""))
        elif mission.last_abort:
            print(f"landing attempts {mission.attempts}, last abort: {mission.last_abort}")
        if isinstance(ctl, TrackController) and hasattr(ctl, "kf"):
            lt = ctl.learned_trim()
            if lt is not None:
                track_ctl.save_lean_trim(*lt)
                print(f"lean learned: fwd {lean_deg(lt[0]):+.2f}° right {lean_deg(lt[1]):+.2f}° "
                      f"(saved to {track_ctl.LEAN_TRIM_FILE.name}, used from the next take-off)")
        if hold_thr_n * mh.LOOP_S >= mh.HOVER_LEARN_MIN_S:
            learned = hold_thr_sum / hold_thr_n
            mh.save_hover(learned)
            print(f"hover throttle learned: {learned:.1f} (saved to {mh.HOVER_FILE.name})")
        print(f"log: {log_path}")


if __name__ == "__main__":
    main()
