#!/usr/bin/env python3
"""
MoCap pose viewer for the drone, adapted from the studio's limo_mocap_viewer.py.

Subscribes to rigid bodies over MQTT and prints each one's pose. It does NOT
command the drone.

    .venv/bin/python conttroller_test/drone_mocap_viewer.py                 # all bodies (rb/#)
    .venv/bin/python conttroller_test/drone_mocap_viewer.py --topic rb/drone545
    .venv/bin/python conttroller_test/drone_mocap_viewer.py --log           # also write a CSV

Message format (from the studio script): JSON {"pos": [x, y, z], "rot": [qx, qy, qz, qw]}
in metres. Motive is Y-UP: pos[1] is height, pos[0] / pos[2] are the floor plane.
Coordinates are shown in Motive's own axes (X, Z floor; Y up) - no remapping here.

Needs >= 3 markers on the drone for Motive to make a rigid body (and a heading).
"""

import argparse
import csv
import json
import math
import secrets
import socket
import sys
import threading
import time
from pathlib import Path

import paho.mqtt.client as mqtt

DEFAULT_BROKER = "rasticvm.internal"    # bare hostname for paho (mqtt.js uses "mqtt://..." - both accepted)
DEFAULT_PORT = 1883
DEFAULT_TOPIC = "rb/drone3_545"          # our drone's rigid body (use rb/# to see every body)
BROKER_IP = "172.16.0.100"               # rasticvm.internal, for when the name can't be looked up
STALE_S = 0.5
LOG_DIR = Path(__file__).with_name("logs")


def quat_to_heading_tilt(qx, qy, qz, qw):
    """Heading about the vertical Y axis and total tilt from vertical, in degrees.
    Uses the rotation matrix, so the heading stays right when the body is tilted
    (the studio's limo formula assumes a level robot)."""
    n = math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw) or 1.0
    qx, qy, qz, qw = qx / n, qy / n, qz / n, qw / n
    r02 = 2 * (qx * qz + qw * qy)
    r22 = 1 - 2 * (qx * qx + qy * qy)
    r11 = 1 - 2 * (qx * qx + qz * qz)          # body up-axis . world up
    heading = math.degrees(math.atan2(r02, r22))
    tilt = math.degrees(math.acos(max(-1.0, min(1.0, r11))))
    return heading, tilt


class Body:
    """Latest pose + smoothed velocity and message rate for one rigid body."""

    def __init__(self):
        self.pos = None
        self.rot = None
        self.heading = None
        self.tilt = None
        self.vel = [0.0, 0.0, 0.0]      # m/s in Motive axes (x, y=up, z)
        self.t = 0.0
        self.times = []

    def update(self, pos, rot, now):
        if self.pos is not None and now > self.t:
            dt = now - self.t
            a = min(1.0, dt / 0.1)      # ~0.1 s smoothing on the velocity estimate
            for i in range(3):
                self.vel[i] += a * ((pos[i] - self.pos[i]) / dt - self.vel[i])
        self.pos, self.rot, self.t = pos, rot, now
        if rot is not None:
            self.heading, self.tilt = quat_to_heading_tilt(*rot)
        self.times = [t for t in self.times if now - t < 1.0] + [now]


class MocapSubscriber:
    def __init__(self, broker, port, topic, logger=None, client_id=""):
        self.broker, self.port, self.topic = broker, port, topic
        # client_id = the name this laptop shows up under on the studio's MQTT visualizer.
        # It must be unique on the broker: two clients with the same ID kick each other off.
        self.client = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, client_id=client_id)
        self.client.on_connect = self._on_connect
        self.client.on_message = self._on_message
        self.lock = threading.Lock()
        self.bodies = {}                # topic -> Body
        self.connected = False
        self.bad_messages = 0
        self.logger = logger

    def _on_connect(self, client, userdata, flags, rc, properties=None):
        self.connected = True
        if isinstance(self.topic, (list, tuple)):       # several rigid bodies, e.g. drone + pad
            client.subscribe([(t, 0) for t in self.topic])
        else:
            client.subscribe(self.topic)

    def _on_message(self, client, userdata, msg):
        now = time.time()
        try:
            data = json.loads(msg.payload.decode())
            pos = [float(v) for v in data.get("pos", [])[:3]]
            rot = data.get("rot")
            rot = [float(v) for v in rot[:4]] if rot and len(rot) >= 4 else None
            if len(pos) < 3:
                raise ValueError("no pos")
        except Exception:
            with self.lock:
                self.bad_messages += 1
            return
        with self.lock:
            body = self.bodies.setdefault(msg.topic, Body())
            body.update(pos, rot, now)
            if self.logger:
                self.logger.writerow([f"{now:.4f}", msg.topic, *[f"{v:.5f}" for v in pos],
                                      *([f"{v:.5f}" for v in rot] if rot else ["", "", "", ""]),
                                      f"{body.heading:.2f}" if body.heading is not None else "",
                                      f"{body.tilt:.2f}" if body.tilt is not None else ""])

    def connect(self):
        self.client.connect(self.broker, self.port, 60)
        self.client.loop_start()

    def stop(self):
        self.client.loop_stop()
        self.client.disconnect()

    def snapshot(self):
        with self.lock:
            return {k: (list(b.pos), b.heading, b.tilt, list(b.vel), len(b.times), time.time() - b.t)
                    for k, b in self.bodies.items()}, self.bad_messages


def main():
    ap = argparse.ArgumentParser(description="View drone pose from MoCap over MQTT")
    ap.add_argument("--broker", default=DEFAULT_BROKER)
    ap.add_argument("--mqtt-port", type=int, default=DEFAULT_PORT)
    ap.add_argument("--topic", default=DEFAULT_TOPIC, help="MQTT topic, e.g. rb/# or rb/drone3_545")
    ap.add_argument("--client-id", default="drone545_viewer_" + secrets.token_hex(2),
                    help="name shown on the studio's MQTT visualizer (must be unique)")
    ap.add_argument("--origin-x", type=float, default=0.0, help="subtract from Motive X")
    ap.add_argument("--origin-z", type=float, default=0.0, help="subtract from Motive Z")
    ap.add_argument("--log", action="store_true", help="write every message to logs/mocap_<time>.csv")
    args = ap.parse_args()
    # accept "mqtt://host[:port]" (the mqtt.js style) as well as a bare host name
    if "://" in args.broker:
        args.broker = args.broker.split("://", 1)[1].rstrip("/")
    if ":" in args.broker:
        args.broker, port = args.broker.rsplit(":", 1)
        args.mqtt_port = int(port)

    logger = f = None
    if args.log:
        LOG_DIR.mkdir(exist_ok=True)
        path = LOG_DIR / time.strftime("mocap_%Y%m%d-%H%M%S.csv")
        f = open(path, "w", newline="")
        logger = csv.writer(f)
        logger.writerow(["t", "topic", "x", "y_up", "z", "qx", "qy", "qz", "qw", "heading_deg", "tilt_deg"])
        print(f"logging to {path}")

    sub = MocapSubscriber(args.broker, args.mqtt_port, args.topic, logger, args.client_id)
    try:
        sub.connect()
    except socket.gaierror as e:
        # "[Errno 8] nodename nor servname provided": the broker's HOSTNAME could not be
        # looked up (nothing to do with our client ID). Skip the lookup by using the IP.
        print(f"cannot look up broker name '{args.broker}' ({e}).\n"
              f"try the IP directly:  --broker {BROKER_IP}")
        sys.exit(1)
    except OSError as e:
        print(f"cannot reach broker {args.broker}:{args.mqtt_port} ({e}).\n"
              "On the lab network? 'No route to host' with the right network usually means macOS "
              "Local Network permission is off for this app (System Settings > Privacy & Security "
              "> Local Network).")
        sys.exit(1)
    print(f"broker {args.broker}:{args.mqtt_port} | topic {args.topic} | client id {args.client_id} "
          "| Ctrl+C to exit")
    print("axes are Motive's: X, Z = floor, Y = height (up)")

    shown = 0
    try:
        while True:
            bodies, bad = sub.snapshot()
            lines = []
            if not bodies:
                lines.append("connected, waiting for messages..." if sub.connected else "connecting...")
            for topic in sorted(bodies):
                (x, y, z), heading, tilt, vel, rate, age = bodies[topic]
                hd = f"hdg {heading:+7.1f}° tilt {tilt:4.1f}°" if heading is not None else "no rotation (single marker?)"
                spd = math.hypot(vel[0], vel[2])
                lines.append(f"{topic:<22} x {x - args.origin_x:+7.3f}  z {z - args.origin_z:+7.3f}  "
                             f"height {y:+6.3f} m | {hd} | floor speed {spd:4.2f} m/s, vert {vel[1]:+5.2f} | "
                             f"{rate:3d} Hz | age {age:4.2f}s" + ("  STALE" if age > STALE_S else ""))
            if bad:
                lines.append(f"({bad} messages could not be parsed)")
            if shown:
                sys.stdout.write(f"\x1b[{shown}F")      # move up and redraw the block
            for line in lines:
                sys.stdout.write(line + "\x1b[K\n")
            sys.stdout.write("\x1b[J")
            sys.stdout.flush()
            shown = len(lines)
            time.sleep(0.5)
    except KeyboardInterrupt:
        print("\nStopping.")
    finally:
        sub.stop()
        if f:
            f.close()


if __name__ == "__main__":
    main()
