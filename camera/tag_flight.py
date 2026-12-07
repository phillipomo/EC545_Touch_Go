# tag_flight.py: runs ON the ESP32-S3-CAM. Flight mode: camera -> AprilTag pose -> UART1.
# The tilt comes from the drone's IMU (GPIO41); without it, from the tag (flag bit 2).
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
from attitude_rx import AttitudeRx
from tilt import level_pose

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
    cam = Camera(pixel_format=PixelFormat.GRAYSCALE, frame_size=getattr(FrameSize, SIZE),
                 fb_count=2, grab_mode=GrabMode.LATEST, **pins)
    cam.set_hmirror(True)  # the sensor's default image is mirrored: tags can't be read in it
    return cam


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
        att = AttitudeRx(link.uart)
        print("tag mode: %dx%d, tag %d, %g mm, %s" % (
            w, h, tid, size, "calibrated" if calibrated else "NOT calibrated (guessed FOV, distances off)"))
        ticks, now, t_print = time.ticks_ms(), 0, 0  # now: ms since start, never wraps
        n = seen = imu = age_max = proc_max = proc_sum = no_frame = 0
        period, last_cap, expo, pose = 22.5, None, 0.5, None
        while True:
            r = tagdet.frame()
            if r is None:  # camera stopped delivering
                no_frame += 1
                if no_frame >= 2:
                    machine.reset()
                continue
            no_frame = 0
            t = time.ticks_ms()
            now += time.ticks_diff(t, ticks)
            ticks = t
            att.poll(now)
            # When was the tag in the picture? The frame starts at r[10], the rows are read out
            # top to bottom over one frame period, and each row's exposure ends at its readout.
            if last_cap is not None:
                d = time.ticks_diff(r[10], last_cap)
                if 15 < d < 35:
                    period += 0.05 * (d - period)
            last_cap = r[10]
            found = r[0]
            row = (r[14][1] + r[14][3] + r[14][5] + r[14][7]) / (4 * h) if found else 0.5
            age = time.ticks_diff(t, r[10]) - int(period * (row - expo / 2))
            x, y, z, tilt = r[4], r[5], r[6], None
            if found:
                tilt = att.at(now - age, now)
                if tilt:
                    x, y, z = level_pose(r[15], r[7], tilt[0], tilt[1])
            age += time.ticks_diff(time.ticks_ms(), t)
            link.send(age, found, r[3] > 1, r[1], r[2], x, y, z, r[7] * 100, tilt is None)
            n += 1
            seen += found
            imu += tilt is not None
            age_max = max(age_max, age)
            proc_max = max(proc_max, r[11])
            proc_sum += r[11]
            if found:
                pose = (x, y, z, r[7], r[2])
            if n % 10 == 0:
                gc.collect()
            if now - t_print >= 1000:
                if verbose:
                    a = att.hist[-1] if att.hist else None
                    print("%4.1f fps  seen %d/%d  age max %d ms  detect avg %.1f max %.1f ms  " % (
                        n * 1000 / (now - t_print), seen, n, age_max, proc_sum / n / 1000, proc_max / 1000) + (
                        "x %+.0f y %+.0f z %.0f mm yaw %+.1f q %d  IMU tilt %d/%d" % (pose + (imu, seen)) if seen else "no tag")
                        + ("  drone roll %+.1f pitch %+.1f (%d/s, bad %d)" % (a[1], a[2], att.good, att.bad) if a and att.good
                           else "  no drone attitude"))
                att.good = att.bad = 0
                t_print = now
                n = seen = imu = age_max = proc_max = proc_sum = 0
                expo = min(1.0, tagdet.exposure() or 0.5)
                if seconds and now > seconds * 1000:
                    break
    finally:
        cam.deinit()
