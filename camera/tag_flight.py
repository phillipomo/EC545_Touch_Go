# tag_flight.py: runs ON the ESP32-S3-CAM. Flight mode: camera -> AprilTag pose -> UART1.
# Wi-Fi stays off. One packet per processed frame, also when no tag is seen (drone_link.py).
# Settings: tag.json on the board (optional), e.g. {"size_mm": 160, "id": 0}
# Lens calibration: calib.json on the board (same file the PC tools use).
import gc
import json
import math
import time

import machine
import tagdet
from camera import Camera, FrameSize, GrabMode, PixelFormat
from cam_usb import PINS
from drone_link import DroneLink

XCLK_MHZ = 40
SIZE = "HQVGA"  # 240x176, full field of view, ~44 fps
HFOV_GUESS = 62  # used only until calib.json exists


def _load(name):
    try:
        with open(name) as f:
            return json.load(f)
    except (OSError, ValueError):
        return {}


def lens(w, h):
    c = _load("calib.json")
    if c.get("width") == w and c.get("height") == h:
        K = c["K"]
        d = (list(c.get("dist", [])) + [0] * 5)[:5]
        return (K[0][0], K[1][1], K[0][2], K[1][2], d), True
    f = w / 2 / math.tan(math.radians(HFOV_GUESS) / 2)
    return (f, f, (w - 1) / 2, (h - 1) / 2, [0] * 5), False


def open_camera():
    pins = dict(PINS)
    pins["xclk_freq"] = XCLK_MHZ * 1_000_000
    return Camera(pixel_format=PixelFormat.GRAYSCALE, frame_size=getattr(FrameSize, SIZE),
                  fb_count=2, grab_mode=GrabMode.LATEST, **pins)


def run(seconds=0, verbose=True):
    """Runs forever, or for `seconds` (tests). Prints one status line per second on USB."""
    cfg = _load("tag.json")
    cam = open_camera()
    try:
        w, h = cam.get_pixel_width(), cam.get_pixel_height()
        (fx, fy, cx, cy, dist), calibrated = lens(w, h)
        size, tid = cfg.get("size_mm", 160), cfg.get("id", 0)
        tagdet.init(size, fx, fy, cx, cy, dist, tid)
        link = DroneLink()
        print("tag mode: %dx%d, tag %d, %g mm, %s" % (
            w, h, tid, size, "calibrated" if calibrated else "NOT calibrated (guessed FOV, distances off)"))
        t0 = t_print = time.ticks_ms()
        n = seen = age_max = proc_max = proc_sum = no_frame = 0
        while True:
            r = tagdet.frame()
            if r is None:  # camera stopped delivering
                no_frame += 1
                if no_frame >= 2:
                    machine.reset()
                continue
            no_frame = 0
            found = r[0]
            age = time.ticks_diff(time.ticks_ms(), r[10])
            link.send(age, found, r[3] > 1, r[1], r[2], r[4], r[5], r[6], r[7] * 100)
            n += 1
            seen += found
            age_max = max(age_max, age)
            proc_max = max(proc_max, r[11])
            proc_sum += r[11]
            if n % 10 == 0:
                gc.collect()
            now = time.ticks_ms()
            dt = time.ticks_diff(now, t_print)
            if dt >= 1000:
                if verbose:
                    print("%4.1f fps  seen %d/%d  age max %d ms  detect avg %.1f max %.1f ms  " % (
                        n * 1000 / dt, seen, n, age_max, proc_sum / n / 1000, proc_max / 1000) + (
                        "x %+.0f y %+.0f z %.0f mm yaw %+.1f q %d" % (r[4], r[5], r[6], r[7], r[2]) if found else "no tag"))
                t_print = now
                n = seen = age_max = proc_max = proc_sum = 0
                if seconds and time.ticks_diff(now, t0) > seconds * 1000:
                    break
    finally:
        cam.deinit()
