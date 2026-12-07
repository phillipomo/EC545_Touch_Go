"""Tests attitude_rx.py: a tilting drone, bursty reads, lost and corrupt packets, clock wrap,
drone reboot and silence.    python test_attitude_rx.py"""
import math
import random
import struct

from attitude_rx import AttitudeRx


def pack(seq, t_ms, roll, pitch):  # same bytes as tag_nav/drone/tagport.att_pack_into
    body = struct.pack("<BHhh", seq & 255, t_ms & 0xFFFF, int(roll * 100), int(pitch * 100))
    return b"\xaa\x57" + body + bytes((sum(body) & 255,))


class Uart:
    def __init__(self):
        self.q = []  # (arrival time, bytes)
        self.now = 0

    def any(self):
        return sum(len(b) for t, b in self.q if t <= self.now)

    def read(self, n):
        out = b"".join(b for t, b in self.q if t <= self.now)
        self.q = [x for x in self.q if x[0] > self.now]
        return out


def true(t):  # 5 deg swings, up to ~45 deg/s
    return 5 * math.sin(t / 110), 4 * math.cos(t / 140)


def main():
    rng = random.Random(1)
    u = Uart()
    a = AttitudeRx(u)
    errs, missing, stale_ok, n = [], 0, True, 0
    drone0 = 64000  # drone clock at t = 0: wraps after 1.5 s
    sends = []
    for k in range(2500):  # 20 s at 125 Hz
        t = 8 * k + rng.choice((0, 0, 0, 1))
        sends.append((t, k))
    f, i = 300.0, 0
    while f < 19900:
        u.now = f
        while i < len(sends) and sends[i][0] <= f:
            t, k = sends[i]
            i += 1
            if 8000 < t < 8400:  # silent for 0.4 s
                continue
            clock = drone0 + t if t < 14000 else t - 14000  # reboot at 14 s
            p = bytearray(pack(k, clock, *true(t)))
            if rng.random() < 0.05:
                continue  # lost
            if rng.random() < 0.03:
                p[rng.randrange(10)] ^= 0x10  # corrupt
            if rng.random() < 0.03:
                p = bytes(rng.randrange(256) for _ in range(5)) + p
            u.q.append((t + 1, bytes(p)))
        a.poll(int(f))
        cap = f - rng.uniform(15, 35)
        r = a.at(cap, int(f))
        quiet = 8070 < f < 8395
        if quiet:
            stale_ok &= r is None
        elif not (8000 < f < 8500 or 14000 < f < 15200) and f > 1500:
            n += 1
            if r is None:
                missing += 1
            else:
                errs.append(max(abs(r[0] - true(cap)[0]), abs(r[1] - true(cap)[1])))
        f += rng.choice((22, 23, 23, 40))  # frame times
    errs.sort()
    med, p99 = errs[len(errs) // 2], errs[int(0.99 * len(errs))]
    print("tilt error at capture time: median %.2f deg, 99%% %.2f deg; unavailable %d of %d frames" % (med, p99, missing, n))
    print("falls back during silence:", stale_ok)
    ok = med < 0.1 and p99 < 0.35 and missing <= 2 and stale_ok
    print("ALL PASS" if ok else "FAILED")
    return 0 if ok else 1


if __name__ == "__main__":
    raise SystemExit(main())
