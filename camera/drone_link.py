# drone_link.py: runs ON the ESP32-S3-CAM. Sends pose packets to the drone over
# UART, in the layout of tag_nav/PROTOCOL.md.
#
#   UART1, TX = GPIO14, RX = GPIO41 (drone attitude, read by attitude_rx.py), 115200 8N1, 3.3 V logic.
#   Nothing but packets goes out on UART1; debug text stays on USB.
#
# Packet (23 bytes, little-endian), one per processed frame:
#   0-1 sync 0xAA 0x55 | 2 version=1 | 3 flags (bit0 tag found+pose valid, bit1 >1 tag,
#     bit2 tilt taken from the tag: no fresh drone attitude)
#   4-5 seq u16 | 6-7 age_ms u16 | 8 tag_id u8 | 9 quality u8
#   10-15 x_mm, y_mm, z_mm i16 (camera position in the tag frame)
#   16-17 yaw i16 (centidegrees) | 18-21 reserved, always 0 | 22 checksum = sum(bytes 2..21) & 0xFF
#
# Fake mode (spec "send us fake packets early"): run_fake() sends slowly changing
# values so the drone side can test wiring and parsing before detection works.
import math
import struct
import time

from machine import UART

UART_ID = 1
TX_PIN = 14
RX_PIN = 41  # camera board only! On the DRONE board GPIO41 drives motor M4.
BAUD = 115200
VERSION = 1
FLAG_FOUND = 0x01
FLAG_MULTI = 0x02
FLAG_TAG_TILT = 0x04
PACKET_LEN = 23
_FMT = "<BBHHBBhhhhhh"  # bytes 2..21


def _i16(v):
    v = int(round(v))
    return -32768 if v < -32768 else 32767 if v > 32767 else v


class DroneLink:
    def __init__(self, uart_id=UART_ID, tx=TX_PIN, rx=RX_PIN, baud=BAUD):
        self.uart = UART(uart_id, baud, bits=8, parity=None, stop=1, tx=tx, rx=rx, rxbuf=1024)
        self.seq = 0
        self.buf = bytearray(PACKET_LEN)
        self.buf[0] = 0xAA
        self.buf[1] = 0x55

    def send(self, age_ms, found=False, multi=False, tag_id=0, quality=0,
             x=0, y=0, z=0, yaw=0, tag_tilt=False):
        """x/y/z in mm, yaw in centidegrees. Call once per processed frame,
        also when no tag was found (found=False zeroes the pose fields)."""
        flags = (FLAG_FOUND | (FLAG_MULTI if multi else 0)) if found else 0
        if found and tag_tilt:
            flags |= FLAG_TAG_TILT
        if not found:
            tag_id = quality = x = y = z = yaw = 0
        age = 0 if age_ms < 0 else 65535 if age_ms > 65535 else int(age_ms)
        q = 0 if quality < 0 else 255 if quality > 255 else int(quality)
        b = self.buf
        struct.pack_into(_FMT, b, 2, VERSION, flags, self.seq, age, tag_id & 0xFF, q,
                         _i16(x), _i16(y), _i16(z), _i16(yaw), 0, 0)
        s = 0
        for i in range(2, 22):
            s += b[i]
        b[22] = s & 0xFF
        self.uart.write(b)
        self.seq = (self.seq + 1) & 0xFFFF
        return b


def decode(pkt):
    """Inverse of DroneLink.send (for tests). Returns a dict, or None if invalid."""
    if len(pkt) != PACKET_LEN or pkt[0] != 0xAA or pkt[1] != 0x55:
        return None
    if sum(pkt[2:22]) & 0xFF != pkt[22]:
        return None
    v = struct.unpack(_FMT, pkt[2:22])
    keys = ("version", "flags", "seq", "age_ms", "tag_id", "quality",
            "x_mm", "y_mm", "z_mm", "yaw_cdeg", "reserved1", "reserved2")
    return dict(zip(keys, v))


def run_fake(rate_hz=30, verbose=True):
    """Send fake packets forever at rate_hz with Wi-Fi off. Pattern (period 20 s):
      x = 200 sin(2πt/8) mm, y = 150 cos(2πt/8) mm, z = 1000 + 300 sin(2πt/20) mm,
      yaw = 30° sin(2πt/12), tag 0, quality 100, age 30 ms.
      Every 10 s, the last 2 s send 'no tag' (flags 0, pose 0) to test that path."""
    link = DroneLink()
    period = 1000 // rate_hz
    t0 = time.ticks_ms()
    nxt = t0
    last_print = t0
    while True:
        now = time.ticks_ms()
        t = time.ticks_diff(now, t0) / 1000
        found = (t % 10) < 8
        x = 200 * math.sin(2 * math.pi * t / 8)
        y = 150 * math.cos(2 * math.pi * t / 8)
        z = 1000 + 300 * math.sin(2 * math.pi * t / 20)
        yaw = 3000 * math.sin(2 * math.pi * t / 12)
        link.send(30, found=found, tag_id=0, quality=100, x=x, y=y, z=z, yaw=yaw)
        if verbose and time.ticks_diff(now, last_print) >= 1000:  # debug on USB only
            last_print = now
            print("fake seq %5d found %d x %5d y %5d z %5d yaw %6d" % (
                link.seq, found, x, y, z, yaw))
        nxt = time.ticks_add(nxt, period)
        d = time.ticks_diff(nxt, time.ticks_ms())
        if d > 0:
            time.sleep_ms(d)
        else:
            nxt = time.ticks_ms()  # fell behind: don't burst
