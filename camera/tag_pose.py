"""AprilTag pose for the drone, PC side (pupil-apriltags + OpenCV).

Implements the math of "Camera -> drone data spec (v1)": the CAMERA's pose in the
TAG frame, so that drone tilt doesn't look like sliding.

Tag frame (spec):  origin = tag centre, X = toward the tag's right edge (as printed),
                   Y = toward its top edge, Z = up out of the tag face toward the camera.
Yaw:               angle from tag +Y to the image's "up" direction, projected onto the
                   tag plane; counter-clockwise seen from above is positive, -180..180.

Run it on the live Wi-Fi feed (join DroneCam-545 first; uses the camera/.venv):
    .venv/Scripts/python tag_pose.py --tag-size 0.150          # prints x y z yaw
    .venv/Scripts/python tag_pose.py --tag-size 0.150 --show   # plus a window with overlay

The same pose math will run on the board for flight (the board can't run Python
packages; the plan is the same AprilTag C library compiled into its firmware).
"""
import argparse
import json
import math
import os
import struct
import time

import cv2
import numpy as np
from pupil_apriltags import Detector

HERE = os.path.dirname(os.path.abspath(__file__))
CALIB_FILE = os.path.join(HERE, "calib.json")

# ---------------------------------------------------------------- calibration
def load_calib(width, height, path=CALIB_FILE, assumed_hfov_deg=62.0):
    """Camera intrinsics for the resolution in use. Uses calib.json (written by
    calibrate.py) if it matches the resolution, else a rough FOV-based guess."""
    if os.path.exists(path):
        with open(path) as f:
            c = json.load(f)
        if c["width"] == width and c["height"] == height:
            K = np.array(c["K"], dtype=np.float64)
            dist = np.array(c["dist"], dtype=np.float64)
            return K, dist, True
    f = (width / 2) / math.tan(math.radians(assumed_hfov_deg) / 2)
    K = np.array([[f, 0, width / 2], [0, f, height / 2], [0, 0, 1]], dtype=np.float64)
    return K, np.zeros(5), False


# ---------------------------------------------------------------- pose math
def camera_pose_in_tag(R_tc, t_tc):
    """R_tc, t_tc: tag->camera transform (p_cam = R_tc @ p_tag + t_tc) with the tag
    frame already in the spec convention. Returns (p, R_ct): camera position in the
    tag frame (p = -R^T t) and camera axes in the tag frame (R^T)."""
    R_ct = R_tc.T
    p = -R_ct @ t_tc.reshape(3)
    return p, R_ct


def yaw_roll_pitch(R_ct):
    """R_ct columns = camera x (image right), y (image down), z (optical axis) in the
    tag frame. Yaw per spec. Roll/pitch are returned as tilts of the optical axis
    away from straight down, about the image-right and image-up axes (see notes)."""
    up = -R_ct[:, 1]  # image "up" direction in the tag frame
    yaw = math.degrees(math.atan2(-up[0], up[1]))  # from +Y, CCW (seen from +Z) positive
    # optical axis expressed in camera coordinates of a level, same-yaw camera:
    down = np.array([0.0, 0.0, -1.0])  # straight down in the tag frame
    d_cam = R_ct.T @ down  # "straight down" seen from the camera
    # rotation about image-right (x): pitch-like, about image-up (-y): roll-like
    tilt_about_right = math.degrees(math.atan2(-d_cam[1], d_cam[2]))
    tilt_about_up = math.degrees(math.atan2(d_cam[0], d_cam[2]))
    return yaw, tilt_about_right, tilt_about_up


class TagPose:
    name = "pupil-apriltags"
    """Detect tag(s) with pupil-apriltags and return the camera pose in the tag frame."""

    def __init__(self, tag_size_m, width, height, family="tag36h11", target_id=0,
                 calib_path=CALIB_FILE, quad_decimate=1.0):
        self.tag_size = tag_size_m  # edge of the BLACK square (not the white border)
        self.target_id = target_id
        self.K, self.dist, self.calibrated = load_calib(width, height, calib_path)
        self.det = Detector(families=family, nthreads=2, quad_decimate=quad_decimate,
                            refine_edges=True, decode_sharpening=0.25)
        s = tag_size_m / 2
        # Object points in the SPEC tag frame (X right, Y up, Z out of the face), in
        # the order pupil-apriltags reports corners: bottom-left, bottom-right,
        # top-right, top-left (counter-clockwise in the image, starting bottom-left).
        # Verified by test_tag_pose.py against rendered tags.
        self.obj = np.array([[-s, -s, 0], [s, -s, 0], [s, s, 0], [-s, s, 0]], dtype=np.float64)

    def process(self, gray):
        """Returns (result, detections). result is None if the target tag isn't seen,
        else a dict with x/y/z in metres, yaw/roll/pitch in degrees, quality, etc."""
        dets = self.det.detect(gray)
        tgt = [d for d in dets if d.tag_id == self.target_id]
        if not tgt:
            return None, dets
        d = max(tgt, key=lambda d: d.decision_margin)
        img_pts = d.corners.astype(np.float64).reshape(-1, 1, 2) - 0.5  # apriltag -> OpenCV pixel centres
        # IPPE_SQUARE wants (-s,s), (s,s), (s,-s), (-s,-s): reorder ours to match.
        order = [3, 2, 1, 0]
        ok, rvec, tvec = cv2.solvePnP(self.obj[order], img_pts[order], self.K, self.dist,
                                      flags=cv2.SOLVEPNP_IPPE_SQUARE)
        if not ok:
            return None, dets
        R_tc, _ = cv2.Rodrigues(rvec)
        p, R_ct = camera_pose_in_tag(R_tc, tvec)
        yaw, about_right, about_up = yaw_roll_pitch(R_ct)
        return {
            "tag_id": d.tag_id, "quality": d.decision_margin, "multi": len(dets) > 1,
            "t": tvec.reshape(3),  # tag centre in the camera frame (right, down, forward), m
            "x": p[0], "y": p[1], "z": p[2], "yaw": yaw,
            "tilt_about_right": about_right, "tilt_about_up": about_up,
            "corners": d.corners, "center": d.center,
        }, dets


def best_tag_pose(tag_size_m, width, height, target_id=0, calib_path=CALIB_FILE):
    """The board's own detector if firmware/tagcore.dll is built, else pupil-apriltags."""
    try:
        from tagcore_pc import BoardTagPose
    except OSError:
        return TagPose(tag_size_m, width, height, target_id=target_id, calib_path=calib_path)
    return BoardTagPose(tag_size_m, width, height, target_id, calib_path)


# ---------------------------------------------------------------- packet (spec v1)
_FMT = "<BBHHBBhhhhhh"


def _i16(v):
    return max(-32768, min(32767, int(round(v))))


def encode_packet(seq, age_ms, res):
    """Same bytes the board sends (drone_link.py). res = TagPose result or None."""
    if res is None:
        body = struct.pack(_FMT, 1, 0, seq & 0xFFFF, min(65535, int(age_ms)), 0, 0, 0, 0, 0, 0, 0, 0)
    else:
        flags = 1 | (2 if res["multi"] else 0)
        body = struct.pack(_FMT, 1, flags, seq & 0xFFFF, min(65535, int(age_ms)), res["tag_id"] & 0xFF,
                           max(0, min(255, int(res["quality"]))), _i16(res["x"] * 1000),
                           _i16(res["y"] * 1000), _i16(res["z"] * 1000), _i16(res["yaw"] * 100),
                           0, 0)  # reserved
    return b"\xAA\x55" + body + bytes([sum(body) & 0xFF])


# ---------------------------------------------------------------- live tool
def draw(img, res, K, dist, tag_size):
    vis = cv2.cvtColor(img, cv2.COLOR_GRAY2BGR) if img.ndim == 2 else img.copy()
    if res is not None:
        c = res["corners"].astype(int)
        cv2.polylines(vis, [c.reshape(-1, 1, 2)], True, (0, 255, 0), 1)
        cv2.circle(vis, tuple(c[0]), 3, (0, 0, 255), -1)  # corner 0 = bottom-left
    return vis


def main():
    ap = argparse.ArgumentParser(description="Live AprilTag pose from the DroneCam Wi-Fi feed")
    ap.add_argument("--tag-size", type=float, required=True,
                    help="edge of the BLACK square in metres (not the white border)")
    ap.add_argument("--id", type=int, default=0, help="landing-pad tag id (spec suggests 0)")
    ap.add_argument("--family", default="tag36h11")
    ap.add_argument("--show", action="store_true", help="window with overlay (Esc quits)")
    args = ap.parse_args()

    from dronecam import DroneCam
    cam = DroneCam()
    tp = None
    t_print = 0
    n = 0; t0 = time.time(); det_ms = []
    print("waiting for frames from DroneCam (join Wi-Fi DroneCam-545)...")
    try:
        while True:
            f = cam.wait(1.0)
            if f is None:
                continue
            gray = f.decode()
            if tp is None:
                tp = TagPose(args.tag_size, f.w, f.h, args.family, args.id)
                print("resolution %dx%d, %s" % (f.w, f.h, "calibrated (calib.json)" if tp.calibrated
                      else "NOT calibrated: using a FOV guess, distances will be off"))
            t = time.perf_counter()
            res, dets = tp.process(gray)
            det_ms.append((time.perf_counter() - t) * 1000)
            n += 1
            if time.time() - t_print > 0.2:
                t_print = time.time()
                rate = n / (time.time() - t0)
                if res:
                    print("%4.1f fps det %4.1f ms | id %d q %3.0f | x %+6.0f y %+6.0f z %6.0f mm | yaw %+7.1f deg"
                          % (rate, np.median(det_ms[-50:]), res["tag_id"], res["quality"],
                             res["x"] * 1000, res["y"] * 1000, res["z"] * 1000, res["yaw"]))
                else:
                    print("%4.1f fps det %4.1f ms | no tag %d (saw %s)" % (
                        rate, np.median(det_ms[-50:]), args.id, [d.tag_id for d in dets]))
            if args.show:
                vis = cv2.resize(draw(gray, res, tp.K, tp.dist, args.tag_size), None, fx=3, fy=3,
                                 interpolation=cv2.INTER_NEAREST)
                if res:
                    cv2.putText(vis, "x %+.0f y %+.0f z %.0f mm yaw %+.1f" % (
                        res["x"] * 1000, res["y"] * 1000, res["z"] * 1000, res["yaw"]),
                        (8, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)
                cv2.imshow("tag_pose", vis)
                if cv2.waitKey(1) == 27:
                    break
    except KeyboardInterrupt:
        pass
    finally:
        cam.close()


if __name__ == "__main__":
    main()
