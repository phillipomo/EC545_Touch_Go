#!/usr/bin/env python3
"""
Measure how far the mocap rigid body's heading is from the drone's real nose, and save it
to heading_offset.json (used by mocap_hold.py and tag_nav/tag_hold.py).

    .venv/bin/python conttroller_test/heading_cal.py

Drone on the floor, motors off. Twice:
  1. press Enter with the drone still,
  2. slide it straight FORWARD (nose first) 30-60 cm without turning it, press Enter.
Redo this whenever markers move or the rigid body is re-created in Motive.
"""

import argparse
import math
import sys
import threading
import time
from pathlib import Path

sys.path.append(str(Path(__file__).resolve().parent.parent / "flight_con"))

from drone_mocap_viewer import DEFAULT_BROKER, DEFAULT_PORT, DEFAULT_TOPIC, MocapSubscriber  # noqa: E402
from mocap_hold import (HEADING_OFFSET_FILE, MOCAP_FRESH_S, heading_offset_from_slide,  # noqa: E402
                        load_heading_offset, save_heading_offset, wrap180)

AVG_S = 1.0
SLIDES = 2
AGREE_DEG = 10.0


def read(mocap, topic):
    bodies, _ = mocap.snapshot()
    b = bodies.get(topic)
    if not b or b[1] is None or b[5] > MOCAP_FRESH_S:
        return None
    return b[0][0], b[0][2], b[1]          # x, z, heading


def average(mocap, topic):
    xs, zs, ss, cs = [], [], [], []
    t_end = time.monotonic() + AVG_S
    while time.monotonic() < t_end:
        r = read(mocap, topic)
        if r:
            xs.append(r[0])
            zs.append(r[1])
            ss.append(math.sin(math.radians(r[2])))
            cs.append(math.cos(math.radians(r[2])))
        time.sleep(0.01)
    if len(xs) < 10:
        raise RuntimeError("no fresh mocap for the drone - is it visible in Motive?")
    n = len(xs)
    return (sum(xs) / n, sum(zs) / n), math.degrees(math.atan2(sum(ss) / n, sum(cs) / n))


def wait_enter(mocap, topic, ref=None):
    """Show a live line until Enter is pressed."""
    done = threading.Event()
    threading.Thread(target=lambda: (sys.stdin.readline(), done.set()), daemon=True).start()
    while not done.is_set():
        r = read(mocap, topic)
        if r is None:
            line = "mocap: drone not visible"
        else:
            line = f"x {r[0]:+.2f} z {r[1]:+.2f} m  hdg {r[2]:+6.1f}°"
            if ref is not None:
                line += f" | slid {math.hypot(r[0] - ref[0][0], r[1] - ref[0][1]):.2f} m," \
                        f" turned {wrap180(r[2] - ref[1]):+.0f}°"
        sys.stdout.write("\r  " + line + "\x1b[K")
        sys.stdout.flush()
        time.sleep(0.1)
    print()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--broker", default=DEFAULT_BROKER)
    ap.add_argument("--mqtt-port", type=int, default=DEFAULT_PORT)
    ap.add_argument("--topic", default=DEFAULT_TOPIC)
    ap.add_argument("--client-id", default="drone545_headingcal")
    args = ap.parse_args()
    if "://" in args.broker:
        args.broker = args.broker.split("://", 1)[1].rstrip("/")

    mocap = MocapSubscriber(args.broker, args.mqtt_port, args.topic, client_id=args.client_id)
    try:
        mocap.connect()
    except OSError as e:
        print(f"cannot reach mocap broker {args.broker}:{args.mqtt_port}: {e}")
        sys.exit(1)
    print(f"current offset: {load_heading_offset():+.1f}° "
          f"({HEADING_OFFSET_FILE.name if HEADING_OFFSET_FILE.exists() else 'none saved'})")

    results = []
    while len(results) < SLIDES:
        k = len(results) + 1
        try:
            print(f"\nSlide {k}/{SLIDES}: drone still on the floor, press Enter.")
            wait_enter(mocap, args.topic)
            p0, h0 = average(mocap, args.topic)
            print("Now slide it straight FORWARD (nose first) 30-60 cm, don't turn it, press Enter.")
            wait_enter(mocap, args.topic, ref=(p0, h0))
            p1, h1 = average(mocap, args.topic)
            off = heading_offset_from_slide(p0, p1, h0, h1)
        except (ValueError, RuntimeError) as e:
            print(f"  redo: {e}")
            continue
        print(f"  offset {off:+.1f}°")
        results.append(off)

    spread = abs(wrap180(results[1] - results[0]))
    mean = wrap180(results[0] + wrap180(results[1] - results[0]) / 2.0)
    if spread > AGREE_DEG:
        print(f"\nslides disagree by {spread:.0f}° (> {AGREE_DEG:.0f}°) - not saved. Run again, "
              f"sliding straighter.")
        sys.exit(1)
    save_heading_offset(mean)
    print(f"\nsaved heading offset {mean:+.1f}° to {HEADING_OFFSET_FILE.name} "
          f"(mocap_hold / tag_hold apply it at start-up)")


if __name__ == "__main__":
    main()
