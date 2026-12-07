# tag_nav/cam_test_sender.py - MicroPython for the ESP32-S3 CAM board: fake tag packets.
#
# Tests the camera -> drone -> laptop link before AprilTag detection is ready.
# Sends the PROTOCOL.md packet at 30 Hz on UART1 (TX GPIO14, RX GPIO41) describing a camera
# circling the tag: radius 0.3 m, height 1.0 +/- 0.1 m, slowly turning. Every 15th frame
# reports "no tag" so the no-tag path gets exercised too.
# It also reads the drone's attitude packets (roll/pitch, ~125 Hz) on RX and prints the rate
# and latest values once a second: tip the drone to check the signs (roll + = right side
# down, pitch + = nose down).
#
#   mpremote connect <cam port> run tag_nav/cam_test_sender.py
#
# The packing below is the reference implementation of PROTOCOL.md: copy it into the
# real camera code.
import math
import struct
import time

TX_PIN, RX_PIN, BAUD = 14, 41, 115200
RATE_HZ = 30


def pack(seq, age_ms, found, tag_id, quality, x_mm, y_mm, z_mm, yaw_cdeg, roll_cdeg=0, pitch_cdeg=0):
    # roll_cdeg / pitch_cdeg fill the reserved bytes 18-21 (v1.1): leave them 0
    body = struct.pack("<BBHHBBhhhhhh", 1, 1 if found else 0, seq & 0xFFFF, max(0, min(65535, age_ms)),
                       tag_id & 0xFF, max(0, min(255, quality)), x_mm, y_mm, z_mm, yaw_cdeg,
                       roll_cdeg, pitch_cdeg)
    return b"\xAA\x55" + body + bytes((sum(body) & 0xFF,))


def att_unpack(b, i=0):
    """Drone -> camera attitude packet (PROTOCOL.md) -> (seq, t_ms, roll_deg, pitch_deg) or None."""
    if len(b) - i < 10 or b[i] != 0xAA or b[i + 1] != 0x57:
        return None
    if sum(b[i + 2:i + 9]) & 0xFF != b[i + 9]:
        return None
    seq, t_ms, r, p = struct.unpack_from("<BHhh", b, i + 2)
    return seq, t_ms, r / 100.0, p / 100.0


class AttReader:
    """Non-blocking reader for the drone's attitude packets."""

    def __init__(self, uart):
        self.uart, self.buf = uart, b""
        self.latest, self.count, self.bad = None, 0, 0

    def poll(self):
        n = self.uart.any()
        if not n:
            return
        b = self.buf + self.uart.read(n)
        i = 0
        while len(b) - i >= 10:
            if b[i] != 0xAA or b[i + 1] != 0x57:
                i += 1
                continue
            a = att_unpack(b, i)
            if a is None:
                self.bad += 1
                i += 1
                continue
            self.latest = a
            self.count += 1
            i += 10
        self.buf = b[i:]


def run(seconds=None):
    from machine import UART
    uart = UART(1, baudrate=BAUD, tx=TX_PIN, rx=RX_PIN, rxbuf=512)
    att = AttReader(uart)
    period_ms = 1000 // RATE_HZ
    seq = 0
    t0 = time.ticks_ms()
    t_next = t0
    t_print = t0
    sent = 0
    print("cam_test_sender: sending fake tag packets on UART1 (TX %d) at %d Hz" % (TX_PIN, RATE_HZ))
    while seconds is None or time.ticks_diff(time.ticks_ms(), t0) < seconds * 1000:
        t = time.ticks_diff(time.ticks_ms(), t0) / 1000.0
        a = 2 * math.pi * t / 8.0                       # one circle every 8 s
        x = int(300 * math.cos(a))
        y = int(300 * math.sin(a))
        z = int(1000 + 100 * math.sin(2 * math.pi * t / 5.0))
        yaw = int(((t * 10.0 + 180) % 360 - 180) * 100)  # turning 10 deg/s
        found = seq % 15 != 0
        uart.write(pack(seq, 35, found, 0, 120, x if found else 0, y if found else 0,
                        z if found else 0, yaw if found else 0))
        seq += 1
        sent += 1
        att.poll()
        if time.ticks_diff(time.ticks_ms(), t_print) >= 1000:
            if att.latest:
                a_txt = "| drone attitude %d/s roll %+.1f pitch %+.1f (bad %d)" % (
                    att.count, att.latest[2], att.latest[3], att.bad)
            else:
                a_txt = "| no drone attitude yet (TAG_UART on? GPIO41 wired?)"
            print("sent %d/s  seq %d  x %d y %d z %d yaw %.1f %s" % (sent, seq, x, y, z, yaw / 100, a_txt))
            sent = 0
            att.count = 0
            t_print = time.ticks_ms()
        t_next = time.ticks_add(t_next, period_ms)
        wait = time.ticks_diff(t_next, time.ticks_ms())
        if wait > 0:
            time.sleep_ms(wait)
        else:
            t_next = time.ticks_ms()


if __name__ == "__main__":
    run()
