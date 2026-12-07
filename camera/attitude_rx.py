# attitude_rx.py: the drone's IMU roll/pitch, received on the camera board (GPIO41).
# Format and rules: tag_nav/PROTOCOL.md, "Drone -> camera: attitude". Also runs on the PC (tests).
#
# The flight loop only reads the UART about twice per frame, so a packet may wait a while in
# the buffer before we see it. Its arrival time is recovered from the drone's own clock: the
# smallest (our time - drone time) seen lately belongs to a packet read right after it arrived.
import struct

MAX_AGE_MS = 50  # older than this: fall back to the tag's tilt
KEEP = 32  # packets kept (~250 ms at 125 Hz)
_WIN_MS = 1000  # clock-offset window


class AttitudeRx:
    def __init__(self, uart):
        self.uart = uart
        self.buf = b""
        self.hist = []  # (our-clock ms, roll, pitch), oldest first
        self.t16 = None  # last drone t_ms
        self.t_drone = 0  # the same, unwrapped
        self.off = None  # our clock - drone clock (minimum of this and the previous window)
        self.win = self.prev = None
        self.win_t = 0
        self.good = self.bad = 0

    def poll(self, now):
        """Read what has arrived. now = our clock in ms, not wrapped (see tag_flight.py)."""
        n = self.uart.any()
        if not n:
            return
        b = self.buf + (self.uart.read(n) or b"")
        i, end, new = 0, len(b) - 9, []
        while i < end:
            if b[i] != 0xAA or b[i + 1] != 0x57:
                i += 1
                continue
            if sum(b[i + 2:i + 9]) & 0xFF != b[i + 9]:
                self.bad += 1
                i += 1
                continue
            new.append(struct.unpack_from("<BHhh", b, i + 2))
            i += 10
        self.buf = b[i:]
        if not new:
            return
        self.good += len(new)
        for _, t16, r, p in new:
            step = 0 if self.t16 is None else (t16 - self.t16) & 0xFFFF
            if step > 2000 or (self.hist and now - self.hist[-1][0] > 2000):  # drone rebooted or long silence
                self.hist = []
                self.off = self.win = self.prev = None
            self.t16 = t16
            self.t_drone += step
            self.hist.append([self.t_drone, r / 100, p / 100])
        d = now - self.t_drone  # only the newest packet can be fresh
        if self.win is None:
            self.win, self.win_t = d, now
        elif now - self.win_t > _WIN_MS:
            self.prev, self.win, self.win_t = self.win, d, now
        elif d < self.win:
            self.win = d
        self.off = self.win if self.prev is None else min(self.win, self.prev)
        if len(self.hist) > KEEP:
            self.hist = self.hist[-KEEP:]

    def at(self, t, now):
        """(roll, pitch) in degrees at our time t, or None if there is no fresh attitude."""
        h = self.hist
        if not h or now - (h[-1][0] + self.off) > MAX_AGE_MS:
            return None
        t -= self.off  # on the drone's clock
        if t >= h[-1][0]:
            return h[-1][1], h[-1][2]
        for k in range(len(h) - 2, -1, -1):
            a = h[k]
            if a[0] <= t:
                c = h[k + 1]
                if c[0] - a[0] > MAX_AGE_MS:  # gap in the data around the picture
                    return None
                w = (t - a[0]) / (c[0] - a[0])
                return a[1] + w * (c[1] - a[1]), a[2] + w * (c[2] - a[2])
        return None
