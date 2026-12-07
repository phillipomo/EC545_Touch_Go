"""The board's own detector (firmware/tagdet/tagcore.c) on the PC, via firmware/tagcore.dll.
Build the DLL with: sh firmware/build_host.sh

It is more accurate than pupil-apriltags, which bundles an older AprilTag library: on a tag
squared up with the image, corner errors are ~0.05 px here and up to 0.2 px there.
"""
import ctypes as ct
import os

import numpy as np

DLL = os.path.join(os.path.dirname(os.path.abspath(__file__)), "firmware", "tagcore.dll")


class Result(ct.Structure):
    _fields_ = [(n, ct.c_int32) for n in ("found", "tag_id", "hamming", "ntags", "mode", "decimate")] + [
        ("margin", ct.c_float), ("side_px", ct.c_float), ("corners", ct.c_float * 8),
        ("x", ct.c_float), ("y", ct.c_float), ("z", ct.c_float), ("yaw", ct.c_float),
        ("about_right", ct.c_float), ("about_up", ct.c_float), ("t", ct.c_float * 3), ("err_px", ct.c_float)]


lib = ct.CDLL(DLL)  # OSError if it isn't built


def init(tag_mm, K, dist=(0, 0, 0, 0, 0), target=0):
    k = (ct.c_float * 4)(K[0][0], K[1][1], K[0][2], K[1][2])
    if lib.tagcore_init(target, ct.c_float(tag_mm), k, (ct.c_float * 5)(*[float(v) for v in np.ravel(dist)[:5]])):
        raise ValueError("tagcore_init: bad tag id (0-9), size or lens values")


def process(img):
    r = Result()
    img = np.ascontiguousarray(img, np.uint8)
    if lib.tagcore_process(img.ctypes.data_as(ct.c_void_p), img.shape[1], img.shape[0], img.shape[1], ct.byref(r)):
        raise RuntimeError("tagcore not initialised")
    return r


class BoardTagPose:
    """Same interface as tag_pose.TagPose. The C code holds one tracker, so use one at a time."""
    name = "board detector"

    def __init__(self, tag_size_m, width, height, target_id=0, calib_path=None):
        import tag_pose
        self.K, self.dist, self.calibrated = tag_pose.load_calib(width, height, calib_path or tag_pose.CALIB_FILE)
        init(tag_size_m * 1000, self.K, self.dist, target_id)

    def process(self, gray):
        r = process(gray)
        if not r.found:
            return None, []
        c = np.array(r.corners, float).reshape(4, 2) + 0.5  # same pixel convention as TagPose
        return {"tag_id": r.tag_id, "quality": r.margin, "multi": r.ntags > 1,
                "x": r.x / 1000, "y": r.y / 1000, "z": r.z / 1000, "yaw": r.yaw, "t": np.array(r.t, float) / 1000,
                "tilt_about_right": r.about_right, "tilt_about_up": r.about_up,
                "corners": c, "center": c.mean(axis=0)}, []
