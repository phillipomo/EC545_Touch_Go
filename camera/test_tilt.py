"""Tests tilt.py with rendered tags: IMU tilt against tag-only tilt.  .venv/Scripts/python test_tilt.py"""
import math
import sys

import numpy as np

import test_tag_pose as T
from tagcore_pc import init, lib, process
from tilt import level_pose


def main():
    T.TAG = 0.16
    init(160, T.K)
    rng = np.random.default_rng(2)
    ok = True
    print("centred hover, tilt <= 5 deg, yaw within 5 deg; x/y error in mm, median / worst 10 %")
    for z in (0.4, 0.6, 1.0):
        e = {"tag only": [], "exact tilt": [], "IMU +-0.5 deg": []}
        ez = []
        for _ in range(80):
            a, b, yaw = rng.uniform(-5, 5, 3)  # a: nose down, b: right side down
            # camera axes in the tag frame, from "down" as seen by the camera
            d = np.array([math.tan(math.radians(b)), -math.tan(math.radians(a)), 1])
            d /= np.linalg.norm(d)
            f = np.array([0, -1.0, 0]) - d * -d[1]
            f /= np.linalg.norm(f)
            s, c = math.sin(math.radians(yaw)), math.cos(math.radians(yaw))
            R = np.outer([c, s, 0], np.cross(d, f)) + np.outer([-s, c, 0], f) + np.outer([0, 0, -1], d)
            assert abs(np.linalg.det(R) - 1) < 1e-9
            p = np.array([*rng.uniform(-0.04, 0.04, 2), z])
            if z == 0.4:
                p[:2] *= 0.5
            im = T.render(p, R)
            im = np.clip(im * 0.7 + 20 + rng.normal(0, 4, im.shape), 0, 255).astype(np.uint8)
            lib.tagcore_reset()
            r = process(im)
            if not r.found:
                ok = False
                continue
            err = lambda q: math.hypot(q[0] - 1000 * p[0], q[1] - 1000 * p[1])
            n1, n2 = rng.normal(0, 0.5, 2)
            e["tag only"].append(err((r.x, r.y)))
            q = level_pose(r.t, r.yaw, b, a)
            e["exact tilt"].append(err(q))
            e["IMU +-0.5 deg"].append(err(level_pose(r.t, r.yaw, b + n1, a + n2)))
            ez.append(abs(q[2] - 1000 * z))
        print("z %.1f m: " % z + "   ".join("%s %.1f / %.1f" % (k, np.median(v), np.percentile(v, 90)) for k, v in e.items())
              + "   height err %.1f" % np.median(ez))
        ok &= np.percentile(e["exact tilt"], 90) < 3
    print("ALL PASS" if ok else "FAILED")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
