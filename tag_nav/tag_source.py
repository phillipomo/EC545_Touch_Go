"""Camera AprilTag pose -> the position/heading/velocity HoldController needs.

The drone forwards each camera packet over BLE (20 bytes, tagport.ble_pack). BleLink
calls on_ble() from its thread; snapshot() is read by the control loop and returns the
same tuple shape as MocapSubscriber's per-body entry:

    (pos (x, height, z), heading_deg, tilt_deg, vel (vx, vy, vz), rate_hz, age_s)

All positions are relative to the tag (see tag_config.py for the frames).
"""
import math
import threading
import time
from collections import deque

import _paths  # noqa: F401
import tag_config as cfg_default
from mocap_hold import body_to_world, world_to_body, wrap180
from tagport import FLAG_VALID, ble_unpack


class AlphaBeta:
    """Position + velocity from irregular, delayed, noisy samples (one axis)."""

    def __init__(self, alpha, beta):
        self.a, self.b = alpha, beta
        self.x = self.v = 0.0
        self.t = None

    def reset(self, t, x):
        self.t, self.x, self.v = t, x, 0.0

    def update(self, t, z):
        if self.t is None or t - self.t > 0.5:     # first sample or long gap: start over
            self.reset(t, z)
            return
        dt = max(t - self.t, 0.005)                 # timestamps jitter with the latency
        self.t = max(t, self.t)
        xp = self.x + self.v * dt
        r = z - xp
        self.x = xp + self.a * r
        self.v += self.b * r / dt

    def at(self, t, lead=1.0):
        return self.x + self.v * max(0.0, t - self.t) * lead


class TagSource:
    def __init__(self, cfg=cfg_default, link=None, clock=time.monotonic):
        self.cfg = cfg
        self.clock = clock
        self.lock = threading.Lock()
        self.f = [AlphaBeta(cfg.ALPHA_XY, cfg.BETA_XY), AlphaBeta(cfg.ALPHA_H, cfg.BETA_H),
                  AlphaBeta(cfg.ALPHA_XY, cfg.BETA_XY)]                        # x, height, z
        self.heading = None
        self.tilt = 0.0
        self.t_meas = None          # capture time of the newest valid measurement (our clock)
        self.raw = None             # newest packet as received
        self.meas = None            # newest converted measurement (pos, heading), unfiltered
        self.valid_times = deque(maxlen=100)
        self.n_rx = self.n_valid = self.n_no_tag = self.n_wrong_id = self.n_low_q = 0
        self.missed = 0             # camera frames never received (seq gaps)
        self.last_seq = None
        if link is not None:
            link.tag_callback = self.on_ble

    # ---------------------------------------------------------- conversion
    def to_ctrl(self, p):
        """Packet -> ((x, height, z) of the drone centre in the controller frame, heading)."""
        c = self.cfg
        _flags, _seq, _age, _id, _q, x, y, z, yaw, _roll, _pitch = p
        X = c.SIGN_X * x / 1000.0
        Y = c.SIGN_Y * y / 1000.0
        heading = wrap180(c.SIGN_YAW * yaw / 100.0 + c.CAM_YAW_OFFSET_DEG)
        dx, dz = body_to_world(c.CAM_FWD_M, c.CAM_RIGHT_M, heading)
        return (-X - dx, z / 1000.0 + c.CAM_DOWN_M, Y - dz), heading

    # ---------------------------------------------------------- input
    def on_ble(self, pkt, t_rx):
        p = ble_unpack(pkt)
        if p is not None:
            self.on_packet(p, t_rx)

    def on_packet(self, p, t_rx):
        flags, seq, age, tag_id, q = p[:5]
        with self.lock:
            self.n_rx += 1
            if self.last_seq is not None:
                gap = (seq - self.last_seq - 1) & 0xFFFF
                if gap < 1000:
                    self.missed += gap
            self.last_seq = seq
            self.raw = p
            if not flags & FLAG_VALID:
                self.n_no_tag += 1
                return
            if self.cfg.TAG_ID is not None and tag_id != self.cfg.TAG_ID:
                self.n_wrong_id += 1
                return
            if q < self.cfg.MIN_QUALITY:
                self.n_low_q += 1
                return
            t = t_rx - age / 1000.0
            pos, heading = self.to_ctrl(p)
            for i in range(3):
                self.f[i].update(t, pos[i])
            self.heading = heading
            self.tilt = math.hypot(p[9], p[10]) / 100.0
            self.meas = (pos, heading)
            self.t_meas = max(t, self.t_meas or t)
            self.n_valid += 1
            self.valid_times.append(t_rx)

    # ---------------------------------------------------------- output
    def snapshot(self, now=None):
        """-> (pos, heading, tilt, vel, rate_hz, age_s) or None before the first valid frame.
        pos is predicted forward by LEAD x age to make up for the camera + link latency."""
        now = self.clock() if now is None else now
        with self.lock:
            if self.t_meas is None:
                return None
            pos = tuple(fl.at(now, self.cfg.LEAD) for fl in self.f)
            vel = tuple(fl.v for fl in self.f)
            rate = sum(1 for t in self.valid_times if now - t < 1.0)
            return pos, self.heading, self.tilt, vel, rate, now - self.t_meas

    def stats(self):
        with self.lock:
            total = self.n_rx + self.missed
            return {"received": self.n_rx, "valid": self.n_valid, "no_tag": self.n_no_tag,
                    "wrong_id": self.n_wrong_id, "low_quality": self.n_low_q, "missed": self.missed,
                    "missed_pct": 100.0 * self.missed / total if total else 0.0}


def rot(theta_deg, x, z):
    """Rotate (x, z) by theta in the controller frame's heading sense (CCW from above)."""
    th = math.radians(theta_deg)
    c, s = math.cos(th), math.sin(th)
    return x * c + z * s, -x * s + z * c


def pad_frame(drone, d_hd, pad, p_hd):
    """Mocap drone pose -> pad frame (pad origin, pad heading 0). Returns (x, h, z, heading)."""
    fwd, right = world_to_body(drone[0] - pad[0], drone[2] - pad[2], p_hd)
    # body (fwd, right) at heading 0 -> controller (x, z) = (-right, fwd)
    return -right, drone[1] - pad[1], fwd, wrap180(d_hd - p_hd)


def tag_in_pad(cfg, x, z):
    """Camera position (tag frame) -> pad frame, with the tag_compare calibration. None if uncalibrated."""
    if cfg.PAD_TAG_ROT_DEG is None:
        return None
    rx, rz = rot(cfg.PAD_TAG_ROT_DEG, x, z)
    return rx + cfg.PAD_TAG_OFFSET_M[0], rz + cfg.PAD_TAG_OFFSET_M[1]


def glide(ctl, goal, dt, v_xy=0.3, v_up=0.2):
    """Slide HoldController's target toward goal (x, h, z) at limited speed and set its
    target_vel feed-forward to match. Returns True once the target sits on the goal."""
    tx, th, tz = ctl.target
    dx, dh, dz = goal[0] - tx, goal[1] - th, goal[2] - tz
    d = math.hypot(dx, dz)
    step = v_xy * dt
    if d > step:
        vx, vz = dx / d * v_xy, dz / d * v_xy
        tx, tz = tx + vx * dt, tz + vz * dt
    else:
        tx, tz, vx, vz = goal[0], goal[2], 0.0, 0.0
    if abs(dh) > v_up * dt:
        vh = math.copysign(v_up, dh)
        th += vh * dt
    else:
        th, vh = goal[1], 0.0
    ctl.target = [tx, th, tz]
    ctl.target_vel = [vx, vh, vz]
    return vx == vz == vh == 0.0
