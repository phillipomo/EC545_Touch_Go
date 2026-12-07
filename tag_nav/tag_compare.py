#!/usr/bin/env python3
"""
Stage 2: check the camera's tag pose against mocap. Nothing is commanded (drone disarmed).

    .venv/bin/python tag_nav/tag_compare.py                     # record, analyse on Ctrl+C
    .venv/bin/python tag_nav/tag_compare.py --analyze tag_nav/logs/tagcmp_<time>.csv
    .venv/bin/python tag_nav/tag_compare.py --no-mocap                 # stage 1: camera link only

Carry the drone by hand over the pad for ~1 minute: different heights (0.3-1.5 m), all
around the tag, and turn it (yaw) a few times. Mocap tracks both the drone and the pad,
so it knows the true drone-relative-to-pad pose. The analysis reports:
  * latency     camera capture -> laptop, beyond what age_ms already accounts for
  * mirror      an axis with the wrong sign (fix SIGN_X / SIGN_Y in tag_config.py)
  * scale       should be 1.00; otherwise the tag size or camera calibration is wrong
  * rotation    tag axes vs the pad rigid body's axes (just how the tag sits on the pad)
  * yaw         sign and offset (SIGN_YAW, CAM_YAW_OFFSET_DEG)
  * height      offset (CAM_DOWN_M; includes marker heights, so judge by eye)
  * residual    camera error left after all corrections (target < 3 cm)
"""

import argparse
import csv
import math
import sys
import time
from pathlib import Path

import _paths  # noqa: F401
import tag_config as cfg
from droneServer import BleLink
from drone_mocap_viewer import DEFAULT_BROKER, DEFAULT_PORT, DEFAULT_TOPIC, MocapSubscriber
from mocap_hold import wrap180
from tag_source import TagSource, pad_frame, rot  # noqa: F401  (rot used by tests)

LOG_DIR = Path(__file__).with_name("logs")
FIELDS = ["kind", "t", "x", "h", "z", "heading", "age", "seq"]   # tag rows: raw camera mm / centideg


# ---------------------------------------------------------------- geometry helpers
def fit_rotation(t, m):
    """Best rotation + scale + translation taking t (list of (x, z)) onto m. -> (theta, scale, c, rms)."""
    n = len(t)
    tx, tz = sum(p[0] for p in t) / n, sum(p[1] for p in t) / n
    mx, mz = sum(p[0] for p in m) / n, sum(p[1] for p in m) / n
    A = B = S = 0.0
    for (a, b), (c, d) in zip(t, m):
        a, b, c, d = a - tx, b - tz, c - mx, d - mz
        A += c * a + d * b
        B += c * b - d * a
        S += a * a + b * b
    theta = math.degrees(math.atan2(B, A))
    scale = math.hypot(A, B) / S if S else 1.0
    rx, rz = rot(theta, tx, tz)
    cx, cz = mx - scale * rx, mz - scale * rz
    err = 0.0
    for (a, b), (c, d) in zip(t, m):
        px, pz = rot(theta, a, b)
        err += (c - (scale * px + cx)) ** 2 + (d - (scale * pz + cz)) ** 2
    return theta, scale, (cx, cz), math.sqrt(err / n)


def interp(series, t):
    """Linear interpolation in a time-sorted list of (t, values...). None outside / across gaps."""
    lo, hi = 0, len(series) - 1
    if hi < 1 or t < series[0][0] or t > series[-1][0]:
        return None
    while hi - lo > 1:
        mid = (lo + hi) // 2
        if series[mid][0] <= t:
            lo = mid
        else:
            hi = mid
    a, b = series[lo], series[hi]
    if b[0] - a[0] > 0.1:
        return None
    w = (t - a[0]) / (b[0] - a[0]) if b[0] > a[0] else 0.0
    out = [a[i] + w * (b[i] - a[i]) for i in range(1, len(a))]
    out[3] = a[4] + w * wrap180(b[4] - a[4])                         # heading
    return out


# ---------------------------------------------------------------- analysis
def analyze(tag_rows, mocap_rows, out=print):
    """tag_rows: (t_capture, x, h, z, heading) from the camera (controller frame, current
    tag_config). mocap_rows: (t, x, h, z, heading) drone in the pad frame. Returns a dict."""
    mocap_rows = sorted(mocap_rows)
    if len(tag_rows) < 30 or len(mocap_rows) < 30:
        out(f"not enough data (camera {len(tag_rows)}, mocap {len(mocap_rows)} samples)")
        return None

    def pairs(lag):
        ps = []
        for r in tag_rows:
            m = interp(mocap_rows, r[0] - lag)
            if m is not None:
                ps.append((r, m))
        return ps

    # 1) extra latency: distance from the pad and height don't depend on any rotation or sign
    best = None
    for lag_ms in range(-100, 301, 5):
        ps = pairs(lag_ms / 1000.0)
        if len(ps) < 30:
            continue
        # constant offsets (marker heights, tag vs pad centre) don't matter: score the variances
        dd = [math.hypot(r[1], r[3]) - math.hypot(m[0], m[2]) for r, m in ps]
        dh = [r[2] - m[1] for r, m in ps]
        e = sum(v * v for v in dd) / len(dd) - (sum(dd) / len(dd)) ** 2 \
            + sum(v * v for v in dh) / len(dh) - (sum(dh) / len(dh)) ** 2
        if best is None or e < best[0]:
            best = (e, lag_ms)
    lag = best[1] / 1000.0
    ps = pairs(lag)
    t = [(r[1], r[3]) for r, _ in ps]
    m = [(mm[0], mm[2]) for _, mm in ps]

    # 2) mirror: fit as is, and with x flipped
    th, sc, c, rms = fit_rotation(t, m)
    th_f, sc_f, c_f, rms_f = fit_rotation([(-a, b) for a, b in t], m)
    mirrored = rms_f < 0.7 * rms
    if mirrored:
        th, sc, c, rms = th_f, sc_f, c_f, rms_f

    # 3) height
    hs = [(r[2], mm[1]) for r, mm in ps]
    n = len(hs)
    mt, mm_ = sum(a for a, _ in hs) / n, sum(b for _, b in hs) / n
    var = sum((a - mt) ** 2 for a, _ in hs)
    h_scale = sum((a - mt) * (b - mm_) for a, b in hs) / var if var > 1e-6 else float("nan")
    h_off = mm_ - mt

    # 4) yaw: sign from how the changes correlate, offset after the position rotation
    yaw = [(r[4], mm[3]) for r, mm in ps]
    num = sum(wrap180(yaw[i][0] - yaw[i - 1][0]) * wrap180(yaw[i][1] - yaw[i - 1][1]) for i in range(1, len(yaw)))
    yaw_span = max(abs(wrap180(a - yaw[0][1])) for _, a in yaw)
    yaw_reversed = num < 0 and yaw_span > 20
    sgn = -1 if yaw_reversed else 1
    d = [wrap180(b - sgn * a - th) for a, b in yaw]
    ang = math.degrees(math.atan2(sum(math.sin(math.radians(v)) for v in d), sum(math.cos(math.radians(v)) for v in d)))
    yaw_rms = math.sqrt(sum(wrap180(v - ang) ** 2 for v in d) / len(d))

    res = {"pairs": len(ps), "lag_ms": best[1], "mirrored": mirrored, "rotation_deg": th, "scale": sc,
           "offset": c, "rms_xy": rms, "h_offset": h_off, "h_scale": h_scale, "yaw_reversed": yaw_reversed,
           "yaw_offset": ang, "yaw_rms": yaw_rms, "yaw_span": yaw_span}

    out(f"\n=== camera vs mocap: {len(ps)} matched samples ===")
    out(f"extra latency     {best[1]:+d} ms  (beyond age_ms; > ~30 ms means age_ms is under-reported)")
    out(f"mirrored axis     {'YES - set SIGN_X = ' + str(-cfg.SIGN_X) + ' in tag_config.py' if mirrored else 'no'}")
    out(f"scale             {sc:.3f} horizontal, {h_scale:.3f} height  "
        + ("(OK)" if abs(sc - 1) < 0.05 and abs(h_scale - 1) < 0.05 else "<< tag size or calibration wrong"))
    out(f"rotation          {th:+.1f} deg  (tag axes vs the pad rigid body: only how the tag sits on the pad)")
    out(f"tag centre        {c[0]:+.3f}, {c[1]:+.3f} m from the pad body's centre (pad frame x, z)")
    out(f"  -> tag_config.py: PAD_TAG_ROT_DEG = {th:.1f}   PAD_TAG_OFFSET_M = ({c[0]:.3f}, {c[1]:.3f})"
        "   (after fixing any mirror / yaw sign and re-running --analyze)")
    out(f"height offset     {h_off:+.3f} m  (mocap - camera; includes marker heights)")
    if yaw_span < 20:
        out(f"yaw               only {yaw_span:.0f} deg of turning recorded - turn the drone more to check yaw")
    else:
        out(f"yaw               {'REVERSED - set SIGN_YAW = ' + str(-cfg.SIGN_YAW) if yaw_reversed else 'sign OK'}"
            f", offset {ang:+.1f} deg -> CAM_YAW_OFFSET_DEG = {cfg.CAM_YAW_OFFSET_DEG + ang:+.1f}"
            f"  (scatter {yaw_rms:.1f} deg)")
    out(f"residual          {rms * 100:.1f} cm horizontal after the fit  "
        + ("(OK)" if rms < 0.03 else "(> 3 cm: camera mount offset? noise? check the plot of the log)"))
    return res


def convert(t, x_mm, y_mm, z_mm, yaw_cdeg, src=None):
    """Raw camera values -> (t, x, h, z, heading) with the CURRENT tag_config settings."""
    src = src or TagSource(cfg)
    (x, h, z), hd = src.to_ctrl((1, 0, 0, 0, 0, x_mm, y_mm, z_mm, yaw_cdeg, 0, 0))
    return t, x, h, z, hd


def load(path):
    """Raw camera rows are converted with the current tag_config, so after changing a sign
    or offset there, --analyze the same file again to check the fix."""
    tag_rows, mocap_rows = [], []
    src = TagSource(cfg)
    with open(path) as f:
        for r in csv.DictReader(f):
            v = [float(r[k]) for k in ("t", "x", "h", "z", "heading")]
            if r["kind"] == "tag":      # columns: x = x_mm, h = z_mm (height), z = y_mm, heading = yaw_cdeg
                tag_rows.append(convert(v[0], v[1], v[3], v[2], v[4], src=src))
            else:
                mocap_rows.append(tuple(v))
    return tag_rows, mocap_rows


# ---------------------------------------------------------------- recording
def main():
    ap = argparse.ArgumentParser(description="Compare the camera tag pose with mocap")
    ap.add_argument("--analyze", metavar="CSV", help="analyse a recorded file instead of recording")
    ap.add_argument("--no-mocap", action="store_true", help="bench link test: camera only, no analysis")
    ap.add_argument("--broker", default=DEFAULT_BROKER)
    ap.add_argument("--mqtt-port", type=int, default=DEFAULT_PORT)
    ap.add_argument("--topic", default=DEFAULT_TOPIC)
    ap.add_argument("--pad-topic", default="rb/landing_pad")
    ap.add_argument("--client-id", default="drone545_tagcmp")
    ap.add_argument("--ble-name", default="pyDrone")
    args = ap.parse_args()
    if args.analyze:
        analyze(*load(args.analyze))
        return
    if "://" in args.broker:
        args.broker = args.broker.split("://", 1)[1].rstrip("/")

    mocap = None
    if not args.no_mocap:
        mocap = MocapSubscriber(args.broker, args.mqtt_port, [args.topic, args.pad_topic], client_id=args.client_id)
        try:
            mocap.connect()
        except OSError as e:
            print(f"cannot reach mocap broker {args.broker}:{args.mqtt_port}: {e}  (--no-mocap for a link test)")
            sys.exit(1)
    link = BleLink(args.ble_name)
    tag = TagSource(cfg, link=link)
    link.start()

    LOG_DIR.mkdir(exist_ok=True)
    path = LOG_DIR / time.strftime("tagcmp_%Y%m%d-%H%M%S.csv")
    f = open(path, "w", newline="")
    log = csv.writer(f)
    log.writerow(FIELDS)
    tag_rows, mocap_rows = [], []
    last_seq = None
    print(f"recording to {path} - carry the drone over the pad (heights, positions, turns). Ctrl+C to analyse.")
    try:
        while True:
            now = time.monotonic()
            bodies = mocap.snapshot()[0] if mocap else {}
            d, p = bodies.get(args.topic), bodies.get(args.pad_topic)
            rel = None
            if d and p and d[1] is not None and p[1] is not None and d[5] < 0.1 and p[5] < 0.3:
                rel = pad_frame(d[0], d[1], p[0], p[1])
                t_m = now - d[5]
                mocap_rows.append((t_m, *rel))
                log.writerow(["mocap", f"{t_m:.4f}", *[f"{v:.4f}" for v in rel], f"{d[5]:.3f}", ""])
            with tag.lock:
                raw, meas, t_meas = tag.raw, tag.meas, tag.t_meas
            if raw is not None and raw[1] != last_seq and meas is not None and raw[0] & 1:
                last_seq = raw[1]
                tag_rows.append(convert(t_meas, raw[5], raw[6], raw[7], raw[8], src=tag))
                # raw camera values (x/y/z mm, yaw centideg), re-converted at analysis time
                log.writerow(["tag", f"{t_meas:.4f}", raw[5], raw[7], raw[6], raw[8], raw[2], raw[1]])
            st = tag.stats()
            cam = f"cam x {meas[0][0]:+.2f} z {meas[0][2]:+.2f} h {meas[0][1]:.2f} hdg {meas[1]:+5.0f}" if meas else "cam: no tag yet"
            mc = (f"mocap x {rel[0]:+.2f} z {rel[2]:+.2f} h {rel[1]:.2f} hdg {rel[3]:+5.0f}" if rel else
                  "mocap off" if mocap is None else "mocap: drone/pad not seen")
            rate = tag.snapshot(now)[4] if tag.t_meas is not None else 0
            sys.stdout.write(f"\r{cam} | {mc} | {rate:2d} Hz, frames {st['valid']} tag / {st['no_tag']} no tag, "
                             f"lost {st['missed_pct']:.1f}% | "
                             f"{link.conn_status}\x1b[K")
            sys.stdout.flush()
            time.sleep(0.01)
    except KeyboardInterrupt:
        pass
    finally:
        link.stop()
        if mocap:
            mocap.stop()
        f.close()
    print()
    st = tag.stats()
    print(f"camera: {st['received']} packets, {st['valid']} with the tag, {st['no_tag']} without, "
          f"{st['missed']} lost ({st['missed_pct']:.1f} %), wrong id {st['wrong_id']}")
    if mocap:
        analyze(tag_rows, mocap_rows)
    print(f"log: {path}")


if __name__ == "__main__":
    main()
