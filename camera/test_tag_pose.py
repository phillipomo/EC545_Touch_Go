"""Checks tag_pose.py against the spec's sanity checks using synthetic images:
the official tag36h11 id 0 is rendered through a pinhole camera at known poses,
then detected (board code if built, else pupil-apriltags) and converted to the spec's tag frame.

    .venv/Scripts/python test_tag_pose.py
"""
import json
import math
import os
import struct
import sys
import tempfile

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from tag_pose import best_tag_pose, encode_packet  # noqa: E402

W, H = 240, 176  # the resolution the camera streams
K = np.array([[200.0, 0, 120], [0, 200.0, 88], [0, 0, 1]])
TAG = 0.20  # black-square edge, m
SS = 4  # render supersampling
LENS_BLUR = 0.6  # px


def official_tag():
    img = cv2.imread(os.path.join(HERE, "tags", "tag36_11_00000.png"), cv2.IMREAD_UNCHANGED)
    g = img[..., :3].mean(axis=2)
    if img.shape[2] == 4:
        g = np.where(img[..., 3] > 0, g, 255)
    return np.where(g > 127, 255, 0).astype(np.uint8)  # 10x10, 1-cell white border


def R_cam(yaw_deg=0.0, tilt_right_deg=0.0, tilt_up_deg=0.0):
    """Camera axes (columns: image right, image down, optical axis) in the tag frame.
    Start straight down with the image top toward the tag top, yaw about +Z (CCW from
    above), then tilt about the camera's own x (image right) / y axes."""
    base = np.array([[1, 0, 0], [0, -1, 0], [0, 0, -1]], dtype=float).T  # columns x_c, y_c, z_c
    a = math.radians(yaw_deg)
    Rz = np.array([[math.cos(a), -math.sin(a), 0], [math.sin(a), math.cos(a), 0], [0, 0, 1]])
    b = math.radians(tilt_right_deg)
    Rx = np.array([[1, 0, 0], [0, math.cos(b), -math.sin(b)], [0, math.sin(b), math.cos(b)]])
    c = math.radians(tilt_up_deg)
    Ry = np.array([[math.cos(c), 0, math.sin(c)], [0, 1, 0], [-math.sin(c), 0, math.cos(c)]])
    return Rz @ base @ Rx @ Ry


def render(p, R_ct, floor=150):  # floor: gray level or an HxW image
    tag = official_tag()
    S = 40  # px per tag cell in the source
    margin = 2  # extra white cells of paper around the tag image
    src = cv2.resize(tag, (10 * S, 10 * S), interpolation=cv2.INTER_NEAREST)
    src = cv2.copyMakeBorder(src, margin * S, margin * S, margin * S, margin * S,
                             cv2.BORDER_CONSTANT, value=255)
    n = 10 + 2 * margin
    cell = TAG / 8
    A = np.array([[cell / S, 0, -n / 2 * cell], [0, -cell / S, n / 2 * cell], [0, 0, 1]])
    R_tc = R_ct.T
    t_tc = -R_ct.T @ np.asarray(p, float)
    Ks = K.copy(); Ks[:2] *= SS
    Ks[:2, 2] += (SS - 1) / 2  # pixel centres at integers, as in OpenCV
    Hm = Ks @ np.column_stack([R_tc[:, 0], R_tc[:, 1], t_tc]) @ A
    if np.isscalar(floor):
        floor = np.full((H, W), floor, np.uint8)
    big = cv2.resize(floor, (W * SS, H * SS), interpolation=cv2.INTER_LINEAR)
    big = cv2.warpPerspective(src, Hm, (W * SS, H * SS), dst=big, flags=cv2.INTER_LINEAR,
                              borderMode=cv2.BORDER_TRANSPARENT)
    img = cv2.resize(big, (W, H), interpolation=cv2.INTER_AREA)
    return cv2.GaussianBlur(img, (0, 0), LENS_BLUR)  # no real lens is perfectly sharp


def angdiff(a, b):
    return (a - b + 180) % 360 - 180


def main():
    calib = os.path.join(tempfile.mkdtemp(), "calib.json")
    with open(calib, "w") as f:
        json.dump({"width": W, "height": H, "K": K.tolist(), "dist": [0, 0, 0, 0, 0]}, f)
    tp = best_tag_pose(TAG, W, H, calib_path=calib)
    print("detector:", tp.name)
    assert tp.calibrated

    cases = [  # (description, position m, yaw, tilt about image-right, tilt about image-up)
        ("1 m straight above, image top = tag top", (0, 0, 1.0), 0, 0, 0),
        ("slide toward tag's right edge -> x up", (0.2, 0, 1.0), 0, 0, 0),
        ("slide toward tag's top edge -> y up", (0, 0.15, 1.0), 0, 0, 0),
        ("turn camera CCW 30 deg -> yaw up", (0, 0, 1.0), 30, 0, 0),
        ("turn camera CW 60 deg -> yaw down", (0.05, 0.05, 0.9), -60, 0, 0),
        ("combined, yaw -135", (-0.12, 0.08, 0.8), -135, 0, 0),
        ("yaw near +180 (wrap)", (0, 0, 1.0), 179, 0, 0),
        ("drone tilt 5 deg about image-right at 1.2 m", (0, 0, 1.2), 0, 5, 0),
        ("drone tilt 5 deg about image-up, offset", (0.1, -0.1, 1.2), 20, 0, 5),
        ("low: 0.5 m, tilted", (0.03, -0.02, 0.5), 45, -4, 3),
    ]
    # Strict checks: z (1.5% + 5 mm) and yaw (1 deg), and no gross x/y error (an axis
    # flip or swap would be >= 25% of the height). The x/y accuracy itself is limited by
    # how well a small tag's tilt can be measured (see the note printed at the end), so
    # it is reported, and the spec's directional checks are tested on differences below.
    ok_all = True
    print("%-46s %26s %28s" % ("case", "truth x y z mm / yaw", "measured x y z mm / yaw"))
    meas = {}
    for name, p, yaw, tr, tu in cases:
        img = render(p, R_cam(yaw, tr, tu))
        res, dets = tp.process(img)
        if res is None:
            print("%-46s NOT DETECTED" % name); ok_all = False; continue
        m = np.array([res["x"], res["y"], res["z"]]) * 1000
        t = np.array(p) * 1000
        meas[name] = (m, res["yaw"])
        xy_err = np.linalg.norm(m[:2] - t[:2])
        z_err = abs(m[2] - t[2])
        yaw_err = abs(angdiff(res["yaw"], yaw))
        ok = z_err < 0.015 * t[2] + 5 and yaw_err < 1.0 and xy_err < 0.25 * t[2]
        ok_all &= ok
        print("%-46s %5.0f %5.0f %5.0f / %+7.1f   %5.0f %5.0f %5.0f / %+7.1f  %s  (xy err %3.0f mm)" % (
            name, *t, yaw, *m, res["yaw"], "ok  " if ok else "FAIL", xy_err))

    # The spec's directional sanity checks, as differences from the centred case.
    c = meas[cases[0][0]][0]
    r = meas[cases[1][0]][0]
    u = meas[cases[2][0]][0]
    dirs = [("slide right 200 mm -> x up", r[0] - c[0], 100),
            ("slide toward top 150 mm -> y up", u[1] - c[1], 75),
            ("turn CCW 30 deg -> yaw up", meas[cases[3][0]][1], 15)]
    for name, val, need in dirs:
        ok = val > need
        ok_all &= ok
        print("direction: %-34s change %+7.1f  %s" % (name, val, "ok" if ok else "FAIL"))

    # Tilt invariance, the reason for the spec: the tag moves in the image, the pose doesn't.
    a = tp.process(render((0, 0, 1.2), R_cam(0, 0, 0)))[0]
    b = tp.process(render((0, 0, 1.2), R_cam(0, 5, 0)))[0]
    shift_px = np.linalg.norm(a["center"] - b["center"])
    print("5 deg tilt moves the tag %.1f px in the image (~%.0f mm at 1.2 m); reported x,y moved %.1f mm"
          % (shift_px, shift_px / K[0, 0] * 1200, 1000 * math.hypot(a["x"] - b["x"], a["y"] - b["y"])))

    # Packet bytes == the spec's reference send()
    res = tp.process(render((0.2, -0.1, 1.0), R_cam(30)))[0]
    pkt = encode_packet(7, 42, res)
    body = struct.pack('<BBHHBBhhhhhh', 1, 1, 7, 42, 0, min(255, int(res["quality"])),
                       round(res["x"] * 1000), round(res["y"] * 1000), round(res["z"] * 1000),
                       round(res["yaw"] * 100), 0, 0)
    ref = b'\xAA\x55' + body + bytes([sum(body) & 0xFF])
    print("packet matches spec reference:", pkt == ref, pkt.hex(" "))
    ok_all &= pkt == ref and len(pkt) == 23
    nf = encode_packet(8, 30, None)
    ok_all &= nf[3] == 0 and nf[10:22] == bytes(12)
    print("ALL PASS" if ok_all else "SOME FAILED")
    return 0 if ok_all else 1


if __name__ == "__main__":
    sys.exit(main())
