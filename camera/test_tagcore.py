"""Tests the board's detector (firmware/tagdet/tagcore.c, built for the PC by
firmware/build_host.sh) against ground truth and against pupil-apriltags.

    .venv/Scripts/python test_tagcore.py
"""
import math
import sys
import time

import cv2
import numpy as np
from pupil_apriltags import Detector

import test_tag_pose as T
from tagcore_pc import init, lib, process


def floor_texture(rng):
    """Busy floor (tiles, speckle), to be honest about false candidates."""
    bg = cv2.resize(rng.integers(90, 190, (12, 16)).astype(np.uint8), (T.W, T.H), interpolation=cv2.INTER_NEAREST)
    return cv2.GaussianBlur(np.clip(bg + rng.normal(0, 12, bg.shape), 0, 255).astype(np.uint8), (0, 0), 0.7)


def main():
    T.TAG = 0.16
    init(160, T.K)
    det = Detector("tag36h11", nthreads=1, quad_decimate=1.0)
    rng = np.random.default_rng(3)
    ok_all = True

    print("Random independent frames (full search), 160 mm tag, tilt <= 8 deg, noise + blur + busy floor")
    print("%5s %5s %9s %9s %14s %22s %22s %8s" % ("z m", "px", "board", "pupil", "corner diff px", "xy err mm med/p90",
                                                "with true tilt", "z err mm"))
    for z in (0.35, 0.5, 0.75, 1.0, 1.5, 2.0):
        n, nb, np_, cd, exy, eimu, ez, eyaw = 60, 0, 0, [], [], [], [], []
        for _ in range(n):
            yaw, (a, b) = rng.uniform(-180, 180), rng.uniform(-8, 8, 2)
            rx = max(0, z * T.W / 2 / T.K[0, 0] - 0.145) * 0.6
            ry = max(0, z * T.H / 2 / T.K[1, 1] - 0.145) * 0.6
            # offsets are in camera directions, so the tag stays in view at any yaw
            R = T.R_cam(yaw, a, b)
            d = R @ np.array([rng.uniform(-rx, rx), rng.uniform(-ry, ry), z])
            p = -d
            img = T.render(p, R, floor_texture(rng))
            img = cv2.GaussianBlur(img, (0, 0), rng.uniform(0.3, 0.8))
            img = np.clip(img * 0.7 + 20 + rng.normal(0, 4, img.shape), 0, 255).astype(np.uint8)
            lib.tagcore_reset()
            r = process(img)
            pd = [q for q in det.detect(img) if q.tag_id == 0]
            np_ += bool(pd)
            if not r.found:
                continue
            nb += 1
            c = np.array(r.corners).reshape(4, 2)
            if pd:
                cd.append(np.abs(c + 0.5 - pd[0].corners).max())
            exy.append(math.hypot(r.x - 1000 * p[0], r.y - 1000 * p[1]))
            q = -R @ np.array(r.t)
            eimu.append(math.hypot(q[0] - 1000 * p[0], q[1] - 1000 * p[1]))
            ez.append(abs(r.z - 1000 * p[2]))
            eyaw.append(abs(T.angdiff(r.yaw, yaw)))
        f = lambda e: "%5.0f / %5.0f" % (np.median(e), np.percentile(e, 90)) if e else "-"
        print("%5.2f %5.0f %6d/%d %6d/%d %14.2f %22s %22s %8.1f  yaw err %.1f" % (
            z, 160 * T.K[0, 0] / z / 1000, nb, n, np_, n, np.median(cd) if cd else -1, f(exy), f(eimu),
            np.median(ez) if ez else -1, np.median(eyaw) if eyaw else -1))
        ok_all &= z > 1.0 or nb >= 0.95 * n

    print("\nMoving track: 600 frames at 44 fps")
    lib.tagcore_reset()
    miss = full = 0
    us = []
    bg = floor_texture(rng)
    for k in range(600):
        t = k / 44
        p = (0.15 * math.sin(2.1 * t), 0.12 * math.cos(1.7 * t), 0.9 + 0.4 * math.sin(0.5 * t))
        img = T.render(p, T.R_cam(40 * math.sin(0.6 * t), 5 * math.sin(3 * t), 5 * math.cos(2.3 * t)), bg)
        img = np.clip(img * 0.7 + 20 + rng.normal(0, 4, img.shape), 0, 255).astype(np.uint8)
        t0 = time.perf_counter()
        r = process(img)
        us.append((time.perf_counter() - t0) * 1e6)
        full += r.mode
        if not r.found:  # only a miss if pupil-apriltags does see the tag
            miss += any(q.tag_id == 0 for q in det.detect(img))
    print("missed %d, full-frame searches %d, median %.0f us per frame on this PC" % (miss, full, np.median(us)))
    ok_all &= miss <= 3

    print("\nPose solver against OpenCV IPPE_SQUARE (with lens distortion)")
    dist = np.array([-0.12, 0.05, 0.001, -0.002, 0.0])
    init(160, T.K, dist)
    lib.tagcore_reset()
    worst = 0
    obj = np.array([[-80, 80, 0], [80, 80, 0], [80, -80, 0], [-80, -80, 0]], float)
    for _ in range(40):
        yaw, (a, b) = rng.uniform(-180, 180), rng.uniform(-15, 15, 2)
        R = T.R_cam(yaw, a, b)
        r = process(T.render(-R @ np.array([0.05, -0.03, 0.6]), R))
        c = np.array(r.corners, float).reshape(4, 2)[[3, 2, 1, 0]]
        _, rv, tv = cv2.solvePnP(obj, c.reshape(-1, 1, 2), T.K, dist, flags=cv2.SOLVEPNP_IPPE_SQUARE)
        pc = -cv2.Rodrigues(rv)[0].T @ tv.ravel()
        worst = max(worst, np.abs(pc - [r.x, r.y, r.z]).max())
    print("largest position difference %.2f mm" % worst)
    ok_all &= worst < 1.0

    init(160, T.K)
    fp = sum(process(floor_texture(rng)).found for _ in range(1000))
    print("\nFalse detections on 1000 tag-free frames:", fp)
    ok_all &= fp == 0

    print("ALL PASS" if ok_all else "SOME FAILED")
    return 0 if ok_all else 1


if __name__ == "__main__":
    sys.exit(main())
