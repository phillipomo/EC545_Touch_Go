#!/usr/bin/env python3
"""
Scripted pyDrone flight from the laptop (laptop acts as the controller).

    .venv/bin/python testFlight.py            # bench test (default): NO take-off
    .venv/bin/python testFlight.py --fly      # take off -> hover -> forward -> hover -> land

Controller must be OFF (the drone accepts one BLE connection).

How control works: every 50 ms we send an 8-byte "controller" packet. The drone's
main.py turns stick bytes into d.control(rol, pit, yaw, thr) (each -100..100) and
buttons into take_off(120 cm) / landing() / stop(). Sticks are *targets* for the
on-board flight controller (tilt / climb), not motor power, and they do little
until the drone has taken off.

Safety:
  * Ctrl+C once  -> sticks neutral + LAND
  * Ctrl+C twice -> STOP (all motors cut immediately; drone drops)
  * Telemetry lost > STALE_LAND_S mid-flight -> LAND (queued; sent on reconnect)
  * The drone itself has no link-loss failsafe: it keeps the last command.
"""

import argparse
import sys
import time

from droneServer import (BTN_LAND, BTN_STOP, BTN_TAKEOFF, BleLink, UdpLink,
                         render_line)

# ----------------------------------------------------------------- flight plan
# Take-off height (120 cm) is fixed in the drone's main.py (Y button handler).
SEQUENCE = [  # (label, seconds, rol, pit, yaw, thr)   values -100..100
    ("climb",    4.0, 0,  0, 0, 0),   # take_off() climbs and holds altitude
    ("hover",    3.0, 0,  0, 0, 0),
    ("forward",  2.0, 0, 30, 0, 0),   # + pitch = forward (verify with bench test)
    ("hover",    2.0, 0,  0, 0, 0),
]
LAND_WAIT_S = 6.0
MIN_BATTERY_V = 3.6
MAX_TILT_DEG = 10.0
STALE_LAND_S = 1.5

# ----------------------------------------------------------------- bench test
BENCH_VALUE = 40
BENCH_HOLD_S = 1.5
AXES = [("rol", "rc_roll"), ("pit", "rc_pitch"), ("yaw", "rc_yaw"), ("thr", "rc_thr")]
RC_FIELDS = [f for _, f in AXES]


class LinkLost(Exception):
    pass


def show(link, label):
    sys.stdout.write(f"\r[{label:>8}] " + render_line(link.snapshot()) + "\x1b[K")
    sys.stdout.flush()


def hold(link, label, seconds, stale_abort=False):
    """Keep the current sticks for `seconds`, showing telemetry. Returns rc samples
    from the second half of the window (for the bench test)."""
    t0 = time.monotonic()
    samples = []
    while (el := time.monotonic() - t0) < seconds:
        snap = link.snapshot()
        if stale_abort and snap["age_s"] is not None and snap["age_s"] > STALE_LAND_S:
            raise LinkLost(f"no telemetry for {snap['age_s']:.1f}s")
        if el > seconds / 2 and snap["status"] == "ok" and "rc_roll" in snap["state"]:
            samples.append({f: snap["state"][f] for f in RC_FIELDS})
        show(link, label)
        time.sleep(0.05)
    return samples


def wait_for_telemetry(link, timeout=40):
    t0 = time.monotonic()
    while time.monotonic() - t0 < timeout:
        snap = link.snapshot()
        if snap["status"] == "ok" and "roll" in snap["state"]:
            hold(link, "connect", 1.0)  # let a few packets through
            print()
            return link.snapshot()
        show(link, "connect")
        time.sleep(0.1)
    print("\nno telemetry from drone: is it on, level/calibrated, and the controller off?")
    sys.exit(1)


def avg(samples):
    return {f: sum(s[f] for s in samples) / len(samples) for f in RC_FIELDS} if samples else None


def emergency_stop(link):
    print("\n!! STOP: cutting motors")
    link.set_sticks()
    for _ in range(3):
        link.press(BTN_STOP)
        time.sleep(0.2)


# ----------------------------------------------------------------- modes
def bench(link):
    print("BENCH TEST: no take-off is sent. Leave the drone flat on the table, hands clear.")
    wait_for_telemetry(link)
    link.set_sticks()
    base = avg(hold(link, "neutral", BENCH_HOLD_S))
    results = []
    for axis, field in AXES:
        for sign in (+1, -1):
            sent = sign * BENCH_VALUE
            link.set_sticks(**{axis: sent})
            got = avg(hold(link, f"{axis}{sent:+d}", BENCH_HOLD_S))
            link.set_sticks()
            hold(link, "neutral", 0.5)
            if not got or not base:
                results.append((axis, sent, None, None, "NO DATA"))
                continue
            delta = got[field] - base[field]
            leaks = [f for f in RC_FIELDS if f != field and abs(got[f] - base[f]) > 2]
            ok = delta != 0 and (delta > 0) == (sent > 0) and not leaks
            note = "PASS" if ok else ("FAIL: also moved " + ",".join(leaks) if leaks
                                      else "FAIL: no change" if delta == 0 else "FAIL: sign inverted")
            results.append((axis, sent, field, delta, note))
    link.set_sticks()
    print("\n\nbaseline echo:", {k: round(v, 1) for k, v in base.items()} if base else None)
    print(f"{'axis':>5} {'sent':>5}  {'echo field':<9} {'change':>8}  result")
    for axis, sent, field, delta, note in results:
        d = f"{delta:+8.1f}" if delta is not None else "      --"
        print(f"{axis:>5} {sent:+5d}  {field or '--':<9} {d}  {note}")
    if all(r[4] == "PASS" for r in results):
        print("\nAll sticks reach the drone with the expected axis and sign.")


def fly(link):
    snap = wait_for_telemetry(link)
    s = snap["state"]
    problems = []
    if s["battery_v"] < MIN_BATTERY_V:
        problems.append(f"battery {s['battery_v']:.2f} V < {MIN_BATTERY_V} V")
    if abs(s["roll"]) > MAX_TILT_DEG or abs(s["pitch"]) > MAX_TILT_DEG:
        problems.append(f"not level (roll {s['roll']:.1f}°, pitch {s['pitch']:.1f}°)")
    if problems:
        print("pre-flight check failed: " + "; ".join(problems))
        sys.exit(1)

    total = sum(step[1] for step in SEQUENCE) + LAND_WAIT_S
    print(f"pre-flight OK: battery {s['battery_v']:.2f} V, roll {s['roll']:+.1f}°, pitch {s['pitch']:+.1f}°")
    print("plan: take off (120 cm) -> " + " -> ".join(f"{l} {t:g}s" for l, t, *_ in SEQUENCE)
          + f" -> land   (~{total:.0f}s)")
    print("Ctrl+C once = LAND, twice = STOP (motors cut).")
    if input("type 'fly' to take off: ").strip().lower() != "fly":
        print("aborted.")
        return

    try:
        link.set_sticks()
        link.press(BTN_TAKEOFF)
        for label, secs, rol, pit, yaw, thr in SEQUENCE:
            link.set_sticks(rol, pit, yaw, thr)
            hold(link, label, secs, stale_abort=True)
        link.set_sticks()
        link.press(BTN_LAND)
        hold(link, "landing", LAND_WAIT_S)
        print("\nlanded (sequence complete).")
    except (KeyboardInterrupt, LinkLost) as e:
        print(f"\n-- {'link lost: ' + str(e) if isinstance(e, LinkLost) else 'Ctrl+C'}: LANDING "
              "(Ctrl+C again to cut motors)")
        link.set_sticks()
        link.press(BTN_LAND)
        try:
            hold(link, "landing", LAND_WAIT_S)
            print()
        except KeyboardInterrupt:
            emergency_stop(link)
    except Exception:
        emergency_stop(link)
        raise


def main():
    ap = argparse.ArgumentParser(description="Scripted pyDrone flight (laptop as controller)")
    ap.add_argument("--fly", action="store_true", help="actually take off and fly SEQUENCE")
    ap.add_argument("--wifi", action="store_true", help="use Wi-Fi/UDP firmware instead of BLE")
    ap.add_argument("--ble-name", default="pyDrone")
    ap.add_argument("--drone-ip", default="192.168.4.1")
    ap.add_argument("--port", type=int, default=2390)
    ap.add_argument("--local-port", type=int, default=2390)
    args = ap.parse_args()

    link = (UdpLink(args.drone_ip, args.port, args.local_port) if args.wifi
            else BleLink(args.ble_name))
    link.start()
    try:
        fly(link) if args.fly else bench(link)
    except KeyboardInterrupt:
        print("\ninterrupted.")
        link.set_sticks()
        if not args.fly:
            link.press(BTN_STOP)  # harmless on the ground
    finally:
        link.set_sticks()
        time.sleep(0.5)  # let the neutral/stop packets go out
        link.stop()
        time.sleep(0.3)


if __name__ == "__main__":
    main()
