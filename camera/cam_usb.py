# cam_usb.py: runs ON the ESP32-S3-CAM v1.2 (MicroPython + camera module).
# Captures frames from the OV3660, JPEG-encodes them, and streams them over USB
# to cam_viewer.py on the PC. Start it from the PC with cam_viewer.py, not by hand.
#
# Hardware JPEG fails on this board ("Failed to capture initial frame"), so the
# sensor runs in RGB565 and the ESP32 encodes JPEG in software (~11 fps at QVGA).
import sys
import time
import jpeg
from camera import Camera, PixelFormat, FrameSize, GrabMode

# ESP32-S3-CAM v1.2 pin map (same as ESP32-S3-EYE / Freenove S3 CAM). Verified.
PINS = dict(
    data_pins=[11, 9, 8, 10, 12, 18, 17, 16],  # D0..D7
    vsync_pin=6, href_pin=7, pclk_pin=13,
    sda_pin=4, scl_pin=5,
    xclk_pin=15, xclk_freq=20_000_000,
    powerdown_pin=-1, reset_pin=-1,
)

SIZES = {
    "QQVGA": (FrameSize.QQVGA, 160, 120),
    "QVGA": (FrameSize.QVGA, 320, 240),
    "HVGA": (FrameSize.HVGA, 480, 320),
    "VGA": (FrameSize.VGA, 640, 480),
}

MAGIC = b"\xaa\x55FRM"  # frame header: MAGIC + 4-byte little-endian length + JPEG


def open_camera(size="QVGA"):
    fs, w, h = SIZES[size]
    cam = Camera(pixel_format=PixelFormat.RGB565, frame_size=fs,
                 fb_count=2, grab_mode=GrabMode.LATEST, **PINS)
    return cam, w, h


def run(size="QVGA", quality=80, vflip=False, hmirror=False):
    cam, w, h = open_camera(size)
    cam.set_vflip(vflip)
    cam.set_hmirror(hmirror)
    enc = jpeg.Encoder(pixel_format="RGB565_BE", quality=quality, width=w, height=h)
    out = sys.stdout.buffer
    try:
        while True:
            j = enc.encode(cam.capture())
            out.write(MAGIC + len(j).to_bytes(4, "little"))
            out.write(j)
    finally:  # Ctrl-C from the PC lands here
        cam.deinit()
        time.sleep_ms(50)
