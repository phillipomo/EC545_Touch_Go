#!/usr/bin/env python3
"""Offline tests for tag_nav (no hardware). Run:  .venv/bin/python tag_nav/tests/test_tag_nav.py"""
import math
import random
import sys
import types
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
import _paths  # noqa: E402,F401
import cam_test_sender  # noqa: E402
import tag_compare  # noqa: E402
import tag_config  # noqa: E402
import tagport  # noqa: E402
from droneServer import Link  # noqa: E402
from mocap_hold import body_to_world, heading_offset_from_slide, world_to_body, wrap180  # noqa: E402
from tag_source import TagSource, glide  # noqa: E402


def cfg(**over):
    c = types.SimpleNamespace(**{k: getattr(tag_config, k) for k in dir(tag_config) if k.isupper()})
    c.__dict__.update(over)
    return c


def test_pack_matches_reference():
    a = tagport.pack(513, 35, 1, 0, 120, -300, 250, 1000, -9000, 15, -20)
    b = cam_test_sender.pack(513, 35, True, 0, 120, -300, 250, 1000, -9000, 15, -20)
    assert a == b and len(a) == tagport.PKT_LEN, (a, b)


def test_parse_roundtrip_and_resync():
    pk = [tagport.pack(i, 30 + i, 1, 0, 100, i * 10, -i * 10, 1000 + i, i * 100) for i in range(50)]
    rng = random.Random(3)
    stream = b""
    for i, p in enumerate(pk):
        if i % 7 == 3:
            stream += bytes(rng.randrange(256) for _ in range(rng.randrange(1, 30)))   # garbage
        if i % 11 == 5:
            bad = bytearray(p)
            bad[12] ^= 0x40                                                         # corrupt
            stream += bytes(bad)
            continue
        stream += p
    par = tagport.Parser()
    got = []
    i = 0
    while i < len(stream):                         # random chunking like a real UART
        n = rng.randrange(1, 40)
        got += par.feed(stream[i:i + n])
        i += n
    want = [i for i in range(50) if i % 11 != 5]
    seqs = [g[1] for g in got]
    assert seqs == want, (seqs, want)
    assert par.bad >= 4, par.bad
    g = next(g for g in got if g[1] == 10)
    assert g == (1, 10, 40, 0, 100, 100, -100, 1010, 1000, 0, 0), g


def test_seq_wrap_and_missed():
    src = TagSource(cfg())
    for s in (65533, 65534, 65535, 0, 3):           # 1, 2 frames lost across the wrap
        src.on_packet((1, s, 30, 0, 100, 0, 0, 1000, 0, 0, 0), 1.0 + s / 1e5)
    assert src.stats()["missed"] == 2, src.stats()


def test_attitude_packet():
    buf = bytearray(tagport.ATT_LEN)
    tagport.att_pack_into(buf, 300, 70000, 4.567, -12.3)        # seq and t_ms wrap
    assert buf[0] == 0xAA and buf[1] == 0x57 and len(buf) == 10
    seq, t_ms, r, p = tagport.att_unpack(buf)
    assert seq == 300 & 0xFF and t_ms == 70000 & 0xFFFF and abs(r - 4.56) < 1e-9 and abs(p + 12.3) < 1e-9
    bad = bytearray(buf)
    bad[5] ^= 1
    assert tagport.att_unpack(bad) is None
    tagport.att_pack_into(buf, 0, 0, 500.0, -500.0)              # clamped to +/-180 deg
    assert tagport.att_unpack(buf)[2:] == (180.0, -180.0)
    # never mistaken for a camera packet by the drone's own parser (different sync)
    assert tagport.Parser().feed(bytes(buf) * 5) == []


def test_camera_reads_drone_attitude():
    """cam_test_sender.AttReader (the camera-side reference) decodes what the drone sends."""
    rng = random.Random(4)
    stream = b""
    buf = bytearray(tagport.ATT_LEN)
    for i in range(40):
        if i % 9 == 4:
            stream += bytes(rng.randrange(256) for _ in range(rng.randrange(1, 15)))
        tagport.att_pack_into(buf, i, 1000 + 8 * i, 0.5 * i, -0.25 * i)
        stream += bytes(buf)

    class FakeUart:
        def __init__(self, data):
            self.data = data

        def any(self):
            return len(self.data)

        def read(self, n):
            n = min(n, rng.randrange(1, 23))
            out, self.data = self.data[:n], self.data[n:]
            return out

    r = cam_test_sender.AttReader(FakeUart(stream))
    seen = []
    while r.uart.data:
        r.poll()
        if r.latest and (not seen or seen[-1] != r.latest):
            seen.append(r.latest)
    assert r.count == 40 and seen[-1] == (39, 1000 + 8 * 39, 19.5, -9.75), (r.count, seen[-1])


def test_ble_forward_and_routing():
    p = (1, 7, 35, 0, 99, -120, 340, 1100, 4500, 10, -10)
    b = tagport.ble_pack(p)
    assert len(b) == 20 and b[0] == 0x54
    q = tagport.ble_unpack(b)
    assert q[2] == 35 + tagport.DRONE_DELAY_MS and q[5:] == p[5:], q
    link = Link()
    got = []
    link.tag_callback = lambda pkt, t: got.append(pkt)
    link._store(b)                                   # tag packet -> callback, not telemetry
    assert got == [b] and link.latest is None
    tel = bytes(36)
    link._store(tel)                                 # telemetry still decoded
    assert link.latest is not None and got == [b]


def test_frame_conversion():
    src = TagSource(cfg())
    # camera 0.3 m toward the tag's right edge, 0.2 m toward its top edge, 1 m up, yaw 90 CCW
    (x, h, z), hd = src.to_ctrl((1, 0, 0, 0, 0, 300, 200, 1000, 9000, 0, 0))
    assert abs(x + 0.3) < 1e-9 and abs(z - 0.2) < 1e-9 and abs(h - 1.0) < 1e-9 and abs(hd - 90) < 1e-9
    # heading 90 CCW: nose = (sin 90, cos 90) = +x = tag -X (left edge). Rotating the tag's +Y
    # (image-up at yaw 0) by 90 deg CCW seen from above points at the tag's -X too: consistent.
    nx, nz = body_to_world(1.0, 0.0, hd)
    assert abs(nx - 1) < 1e-9 and abs(nz) < 1e-9
    # mount offset: camera 5 cm ahead of the centre, drone facing +z -> centre is 5 cm behind
    src = TagSource(cfg(CAM_FWD_M=0.05))
    (x, h, z), _ = src.to_ctrl((1, 0, 0, 0, 0, 0, 0, 1000, 0, 0, 0))
    assert abs(z + 0.05) < 1e-9 and abs(x) < 1e-9


def test_filter_and_age():
    clock = [0.0]
    src = TagSource(cfg(), clock=lambda: clock[0])
    rng = random.Random(1)
    v = 0.2                                           # drone moving +x at 0.2 m/s
    for i in range(90):
        t_cap = i / 30
        t_rx = t_cap + 0.06
        X = -(v * t_cap) + rng.gauss(0, 0.02)          # controller x = -tag X
        src.on_packet((1, i, 60, 0, 100, round(X * 1000), 0, 1200, 0, 0, 0), t_rx)
    clock[0] = 89 / 30 + 0.07
    pos, hd, _tilt, vel, rate, age = src.snapshot()
    assert abs(vel[0] - v) < 0.08, vel
    assert abs(pos[1] - 1.2) < 0.02 and abs(age - 0.07) < 1e-6, (pos, age)


def test_glide():
    ctl = types.SimpleNamespace(target=[1.0, 0.5, 0.0], target_vel=[0, 0, 0])
    t = 0.0
    while not glide(ctl, (0.0, 1.2, 0.0), 0.02):
        t += 0.02
        assert t < 10
    assert abs(t - max(1.0 / 0.3, 0.7 / 0.2)) < 0.05, t   # horizontal 3.33 s, height 3.5 s: slower one
    assert ctl.target == [0.0, 1.2, 0.0] and ctl.target_vel == [0.0, 0.0, 0.0]


def test_dry_run_directions():
    """tag_dry.dry_step: the controller's response to the drone held off-target, in the drone's
    own directions (heading 0: nose = tag +Y, right side = tag +X)."""
    import mocap_hold as mh
    import tag_dry

    def respond(x_mm, y_mm, z_mm, yaw_cdeg, engage_first=False):
        clock = [0.0]
        src = TagSource(cfg(), clock=lambda: clock[0])
        ctl = mh.HoldController()
        st = {"engaged": False, "height": 1.2, "hover": 88}
        seq = 0

        def feed(x, y, z, yaw, n=60):
            nonlocal seq
            for _ in range(n):
                clock[0] += 1 / 30
                src.on_packet((1, seq, 30, 0, 100, x, y, z, yaw, 0, 0), clock[0])
                seq += 1

        if engage_first:                       # engage at the target, then move
            feed(0, 0, 1200, 0)
            tag_dry.dry_step(src, ctl, st, clock[0] + 0.01)
        feed(x_mm, y_mm, z_mm, yaw_cdeg)
        sticks, dbg, _ = tag_dry.dry_step(src, ctl, st, clock[0] + 0.01)
        assert dbg is not None
        return sticks, dbg, ctl

    (rol, pit, yaw, thr), dbg, _ = respond(-200, 0, 1200, 0)         # drone 0.2 m to its own LEFT
    assert rol > 0 and abs(pit) <= 1 and dbg["e_right"] > 0.15, (rol, pit, dbg)
    assert "LEFT" in tag_dry.describe((rol, pit, yaw, thr), dbg, 88)[0]
    (rol, pit, yaw, thr), dbg, _ = respond(0, 200, 1200, 0)          # 0.2 m AHEAD (nose direction)
    assert pit < 0 and abs(rol) <= 1, (rol, pit, dbg)
    (rol, pit, yaw, thr), dbg, ctl = respond(0, 0, 900, 0)           # 0.3 m low
    assert thr > ctl.hover and "CLIMB" in tag_dry.describe((rol, pit, yaw, thr), dbg, ctl.hover)[1]
    (rol, pit, yaw, thr), dbg, _ = respond(0, 0, 1200, -1000, engage_first=True)   # turned 10 deg CW
    assert yaw < 0, (yaw, dbg)
    (rol, pit, yaw, thr), dbg, ctl = respond(0, 0, 1200, 0)          # on target: nothing to do
    assert (rol, pit, yaw) == (0, 0, 0) and thr == ctl.hover, (rol, pit, yaw, thr)
    # no fresh tag -> all zero
    src = TagSource(cfg(), clock=lambda: 0.0)
    assert tag_dry.dry_step(src, mh.HoldController(), {"engaged": False, "height": 1.2, "hover": 88}, 0.0)[0] \
        == (0, 0, 0, 0)
    # it can never arm the drone: no ARM button anywhere in the script
    text = Path(tag_dry.__file__).read_text()
    assert "BTN_ARM" not in text and ".press(" not in text


def synthetic(rot_deg=25.0, off=(0.04, -0.03), mirror=False, yaw_rev=False, yaw_off=0.0, lag=0.06,
              scale=1.0, noise=0.01):
    """Make camera rows (in the current, uncorrected config) and mocap pad-frame rows."""
    rng = random.Random(5)
    tag_rows, mocap_rows = [], []
    for i in range(3000):                               # 30 s of mocap at 100 Hz
        t = i / 100
        x = 0.5 * math.sin(t * 0.7)
        z = 0.4 * math.sin(t * 0.43 + 1)
        h = 0.8 + 0.4 * math.sin(t * 0.3)
        hd = wrap180(60 * math.sin(t * 0.25))
        rx, rz = tag_compare.rot(rot_deg, x, z)          # tag frame -> pad frame
        mocap_rows.append((t, rx + off[0], h + 0.05, rz + off[1], wrap180(hd + rot_deg)))
        if i % 3 == 0:                                   # camera at ~33 Hz, measured lag s late
            cx = (-x if mirror else x) * scale + rng.gauss(0, noise)
            tag_rows.append((t + lag, cx, h * scale + rng.gauss(0, noise), z * scale + rng.gauss(0, noise),
                             wrap180((-hd if yaw_rev else hd) - yaw_off)))
    return tag_rows, mocap_rows


def test_compare_analysis():
    quiet = lambda *a: None  # noqa: E731
    r = tag_compare.analyze(*synthetic(), out=quiet)
    assert not r["mirrored"] and not r["yaw_reversed"], r
    assert abs(r["lag_ms"] - 60) <= 10 and abs(r["rotation_deg"] - 25) < 1 and abs(r["scale"] - 1) < 0.02, r
    assert abs(r["yaw_offset"]) < 1 and abs(r["h_offset"] - 0.05) < 0.01 and r["rms_xy"] < 0.02, r
    r = tag_compare.analyze(*synthetic(mirror=True), out=quiet)
    assert r["mirrored"], r
    r = tag_compare.analyze(*synthetic(yaw_rev=True), out=quiet)
    assert r["yaw_reversed"], r
    r = tag_compare.analyze(*synthetic(yaw_off=12.0), out=quiet)
    assert abs(r["yaw_offset"] - 12) < 1, r
    r = tag_compare.analyze(*synthetic(scale=0.9), out=quiet)
    assert abs(r["scale"] - 1 / 0.9) < 0.03 and abs(r["h_scale"] - 1 / 0.9) < 0.03, r


def test_heading_offset_from_slide():
    """heading_cal: slide nose-first; offset makes mocap heading point along the slide."""
    off = heading_offset_from_slide
    assert abs(off((0, 0), (0, 0.5), 0, 0)) < 1e-6                 # +z, heading 0 -> aligned
    assert abs(off((0, 0), (0.5, 0), 0, 0) - 90) < 1e-6            # +x, heading 0 -> +90
    assert abs(off((0, 0), (0.5, 0), 90, 90)) < 1e-6               # +x, heading 90 -> aligned
    assert abs(off((0, 0), (-0.01, -0.5), 175, -175) - 1.15) < 0.05   # headings straddle +/-180
    # with the offset applied, the slide reads as pure forward motion
    for h_mocap, true_nose in ((30, -70), (-160, 120), (5, 5)):
        p1 = body_to_world(0.4, 0.0, true_nose)
        o = off((0, 0), p1, h_mocap, h_mocap)
        f, r = world_to_body(p1[0], p1[1], wrap180(h_mocap + o))
        assert abs(f - 0.4) < 1e-6 and abs(r) < 1e-6, (h_mocap, true_nose, o, f, r)
    for bad in (((0, 0), (0, 0.1), 0, 0), ((0, 0), (0, 0.5), 0, 20)):   # too short / turned
        try:
            off(*bad)
        except ValueError:
            continue
        raise AssertionError(f"expected ValueError for {bad}")


if __name__ == "__main__":
    fails = 0
    for name, fn in list(globals().items()):
        if name.startswith("test_") and callable(fn):
            try:
                fn()
                print(f"ok    {name}")
            except Exception as e:  # noqa: BLE001
                fails += 1
                print(f"FAIL  {name}: {type(e).__name__}: {e}")
    print(f"\n{'all passed' if not fails else f'{fails} failed'}")
    sys.exit(1 if fails else 0)
