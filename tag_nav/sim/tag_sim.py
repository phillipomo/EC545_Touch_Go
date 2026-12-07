#!/usr/bin/env python3
"""Simulated drone flying HoldController from camera tag measurements.

    .venv/bin/python tag_nav/sim/tag_sim.py            # standard table
    .venv/bin/python tag_nav/sim/tag_sim.py --sweep    # also sweep the filter settings

Drone physics are the ones used to tune mocap_hold.py (0.12 s attitude lag, 80 ms
command delay, ~33 Hz Bluetooth, integer sticks, 1 deg lean bias, wrong hover estimate,
3 deg/s heading drift, light drag). On top: a camera that sees the drone's position
relative to the pad at --rate Hz with Gaussian noise, camera latency, a random BLE delay,
and lost frames. The pad can be pushed across the floor to test following.
"""
import argparse
import collections
import math
import random
import sys
import types
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
import _paths  # noqa: E402,F401
import mocap_hold as mh  # noqa: E402
import tag_config  # noqa: E402
from tag_source import TagSource, glide  # noqa: E402

G = 9.81
GOAL = (0.0, 0.6, 0.0)          # hold height over the tag (tag_hold --height)


def make_cfg(**over):
    c = types.SimpleNamespace(**{k: getattr(tag_config, k) for k in dir(tag_config) if k.isupper()})
    for k, v in over.items():
        setattr(c, k, v)
    return c


def run(cfg, seed=1, secs=20.0, rate=30.0, noise_xy=0.02, noise_h=0.03, noise_yaw=1.5,
        cam_lat=0.040, ble_lat=(0.010, 0.030), drop=0.05, pad_v=0.0, pad_t=(8.0, 12.0),
        hover_true=79.0, hover_est=75, bias=1.0, dt=0.005, delay_s=0.08, start=(0.3, 1.0, -0.2),
        heading0=-30.0):
    rng = random.Random(seed)
    clock = [0.0]
    src = TagSource(cfg, clock=lambda: clock[0])
    ctl = mh.HoldController()

    x, h, z = start
    vx = vz = vh = 0.0
    psi = heading0
    pad_x = 0.0
    roll = pitch = 0.0
    delay = collections.deque([(0, 0, 0, hover_est)] * max(1, int(delay_s / dt)))
    cmd = sent = (0, 0, 0, hover_est)
    pending = []                      # (t_deliver, packet)
    seq = 0
    t = 0.0
    t_cam = t_ctl = t_send = 0.0
    engaged = False
    coast_steps = lost = 0
    errs, cmds = [], []

    while t < secs:
        clock[0] = t
        pad_vx = pad_v if pad_t[0] <= t < pad_t[1] else 0.0
        pad_x += pad_vx * dt

        # camera frame
        if t >= t_cam:
            t_cam += 1.0 / rate
            seq += 1
            if rng.random() >= drop:
                rx, rz = x - pad_x, z                          # drone relative to the pad
                X = -(rx + rng.gauss(0, noise_xy))             # controller x = -tag X
                Y = rz + rng.gauss(0, noise_xy)                # controller z = tag Y
                Z = h + rng.gauss(0, noise_h)
                yaw = mh.wrap180(psi + rng.gauss(0, noise_yaw))
                age_ms = int(cam_lat * 1000) + 4
                p = (1, seq & 0xFFFF, age_ms, 0, 100, round(X * 1000), round(Y * 1000), round(Z * 1000),
                     round(yaw * 100), 0, 0)
                pending.append((t + cam_lat + 0.004 + rng.uniform(*ble_lat), p))
        for item in [q for q in pending if q[0] <= t]:
            src.on_packet(item[1], item[0])
            pending.remove(item)

        # laptop control loop, 50 Hz
        if t >= t_ctl:
            t_ctl += mh.LOOP_S
            snap = src.snapshot(t)
            if snap is not None:
                pos, hd, _tilt, vel, _rate, age = snap
                if not engaged:
                    ctl.engage(pos, hd, hover_est)
                    engaged = True
                glide(ctl, GOAL, mh.LOOP_S)
                if age > cfg.TAG_COAST_S:
                    lost += 1
                    cmd = (0, 0, 0, round(ctl.hover + ctl.i_h))
                elif age > cfg.TAG_FRESH_S:
                    coast_steps += 1
                    cmd = (0, 0, 0, round(ctl.hover + ctl.i_h))
                else:
                    cmd, _ = ctl.update(pos, vel, hd, mh.LOOP_S)
                cmds.append((t, cmd))
        if t >= t_send:
            sent = cmd
            t_send += mh.COMMAND_PERIOD_S

        # drone
        delay.append(sent)
        rc, pc, yc, tc = delay.popleft()
        roll += (rc / 5 + bias - roll) * dt / 0.12
        pitch += (pc / 5 - pitch) * dt / 0.12
        ax, az = mh.body_to_world(G * math.tan(math.radians(pitch)), G * math.tan(math.radians(roll)), psi)
        vx = (vx + ax * dt) * (1 - 0.3 * dt)
        vz = (vz + az * dt) * (1 - 0.3 * dt)
        vh += G * ((tc / hover_true) ** 2 - 1) * dt
        x += vx * dt
        z += vz * dt
        h += vh * dt
        psi += (-yc / 100 * 120 + 3.0) * dt
        errs.append((t, math.hypot(x - pad_x - GOAL[0], z - GOAL[2]), h - GOAL[1]))
        t += dt

    settle_from = 6.0
    steady = [e for e in errs if e[0] >= settle_from and not (pad_t[0] <= e[0] < pad_t[1] + 3.0 and pad_v)]
    moving = [e for e in errs if pad_v and pad_t[0] <= e[0] < pad_t[1] + 3.0]
    tilt_cmds = [math.hypot(c[0], c[1]) / 5 for tc_, c in cmds if tc_ >= settle_from]
    rms = lambda v: math.sqrt(sum(a * a for a in v) / len(v)) if v else float("nan")  # noqa: E731
    return {
        "xy_rms": rms([e[1] for e in steady]),
        "xy_max": max(e[1] for e in steady),
        "h_rms": rms([e[2] for e in steady]),
        "follow_max": max((e[1] for e in moving), default=float("nan")),
        "tilt_rms": rms(tilt_cmds),
        "coast": coast_steps, "lost": lost,
        "max_err": max(e[1] for e in errs if e[0] > 3.0),
    }


def summary(label, cfg, seeds=range(1, 11), **kw):
    rs = [run(cfg, seed=s, **kw) for s in seeds]
    avg = lambda k: sum(r[k] for r in rs) / len(rs)  # noqa: E731
    worst = lambda k: max(r[k] for r in rs)  # noqa: E731
    line = (f"{label:<44} xy rms {avg('xy_rms') * 100:4.1f} cm (max {worst('xy_max') * 100:4.1f})"
            f" | h rms {avg('h_rms') * 100:4.1f} cm | tilt cmd rms {avg('tilt_rms'):4.2f} deg")
    if kw.get("pad_v"):
        line += f" | follow max {worst('follow_max') * 100:4.1f} cm"
    line += f" | coast {worst('coast')} lost {worst('lost')}"
    print(line)
    return rs


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--sweep", action="store_true", help="sweep ALPHA / BETA / LEAD")
    args = ap.parse_args()
    cfg = make_cfg()
    mh.KD_XY = cfg.KD_XY                      # the tag-mode gain, as tag_hold.py sets it
    print(f"defaults: XY {cfg.ALPHA_XY}/{cfg.BETA_XY} H {cfg.ALPHA_H}/{cfg.BETA_H} LEAD {cfg.LEAD} | gains KP_XY {mh.KP_XY} KD_XY {mh.KD_XY}\n")

    print("-- reference: mocap-like (120 Hz, 1 mm noise, 10 ms, no drops)")
    summary("mocap-like", make_cfg(ALPHA_XY=0.9, BETA_XY=0.3, ALPHA_H=0.9, BETA_H=0.3, LEAD=1.0), rate=120, noise_xy=0.001, noise_h=0.001,
            noise_yaw=0.2, cam_lat=0.0, ble_lat=(0.005, 0.015), drop=0.0)
    print("-- camera, expected (30 Hz, 20/30 mm noise, 40 ms + BLE, 5 % drops)")
    summary("tag, default settings", cfg)
    summary("tag, pad pushed 0.2 m/s for 4 s", cfg, pad_v=0.2)
    print("-- harder cameras")
    summary("tag, 15 Hz", cfg, rate=15)
    summary("tag, 40/60 mm noise", cfg, noise_xy=0.04, noise_h=0.06)
    summary("tag, 100 ms camera latency", cfg, cam_lat=0.100)
    summary("tag, 20 % drops", cfg, drop=0.20)

    if args.sweep:
        print("\n-- horizontal filter sweep (expected camera)")
        for a in (0.2, 0.3, 0.4, 0.5):
            for b in (0.03, 0.05, 0.08):
                summary(f"ALPHA_XY {a} BETA_XY {b}", make_cfg(ALPHA_XY=a, BETA_XY=b))
        print("\n-- height filter sweep")
        for a in (0.3, 0.4, 0.5):
            for b in (0.08, 0.12, 0.18):
                summary(f"ALPHA_H {a} BETA_H {b}", make_cfg(ALPHA_H=a, BETA_H=b))
        for lead in (0.0, 0.5, 1.0):
            summary(f"LEAD {lead}", make_cfg(LEAD=lead))
        print("\n-- derivative gain (expected camera)")
        kd0 = mh.KD_XY
        for s in (0.5, 0.6, 0.8, 1.0):
            mh.KD_XY = kd0 * s
            summary(f"KD_XY x{s} ({mh.KD_XY:.1f})", cfg)
        mh.KD_XY = kd0


if __name__ == "__main__":
    main()
