#!/usr/bin/env python3
"""
pyDrone telemetry viewer.

The laptop stands in for the pyDrone controller (controller must be OFF -- the
drone accepts only one connection). It sends NEUTRAL control packets every
50 ms and decodes the state packet the drone sends back for each one.

Transports:
  BLE  (default) - drone runs 01Studio's Bluetooth example: BLE peripheral named
                   "pyDrone", Nordic UART service. Needs: pip install bleak
  Wi-Fi (--wifi) - drone runs the WiFi_Control example: open AP "pyDrone",
                   UDP 192.168.4.1:2390. Join that Wi-Fi first.

Usage:
    .venv/bin/python droneServer.py            # one live line in the terminal
    .venv/bin/python droneServer.py --web      # plus browser view at http://localhost:8080
    .venv/bin/python droneServer.py --raw      # also show the raw decoded field list

Safety: this script only ever sends sticks-centred / no-button packets. It never
sends the take-off code (24), so it cannot start the motors.

Protocol (01Studio pyDrone examples):
  controller -> drone : 8 bytes, bytes 1-4 sticks (101..154 = dead zone), byte 5 button
  drone -> controller : N x big-endian uint16, each value + 32768
       0 roll  1 pitch  2 yaw        (deg * 100)
       3 rc_roll 4 rc_pitch 5 rc_yaw 6 rc_thr  (stick inputs)
       7 battery (10 mV units)       8 altitude (cm)
       9..12 motor 1-4, only if the drone firmware sends them
"""

import argparse
import asyncio
import json
import socket
import sys
import threading
import time
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

# Controller packet: [id=1, LX(rol), LY(pit), RX(yaw), RY(thr), buttons, extra, mode=6]
BTN_NONE, BTN_TAKEOFF, BTN_LAND, BTN_STOP = 8, 24, 72, 136   # Y=24, A=72, X=136
NEUTRAL_PACKET = bytes([1, 128, 128, 128, 128, BTN_NONE, 0, 6])  # sticks centred, no button


def _axis_byte(v: int) -> int:
    """Inverse of the drone's on_rx mapping: -100..100 -> stick byte."""
    v = max(-100, min(100, int(v)))
    if v == 0:
        return 128            # inside the 101..154 dead zone
    return 100 + v if v < 0 else 155 + v


def make_packet(rol=0, pit=0, yaw=0, thr=0, button=BTN_NONE) -> bytes:
    """Build an 8-byte controller packet. Axis values are -100..100."""
    return bytes([1, _axis_byte(rol), _axis_byte(pit), _axis_byte(yaw), _axis_byte(thr), button, 0, 6])
SEND_PERIOD_S = 0.05                                  # same 50 ms as the real controller
STALE_AFTER_S = 1.0

# Nordic UART service used by the drone's ble_simple_peripheral.py
UART_RX_UUID = "6e400002-b5a3-f393-e0a9-e50e24dcca9e"  # we write control packets here
UART_TX_UUID = "6e400003-b5a3-f393-e0a9-e50e24dcca9e"  # drone notifies state here


# --------------------------------------------------------------------------- decode
def decode(pkt: bytes) -> dict:
    """Decode one drone state packet into a dict of physical values."""
    n = len(pkt) // 2
    raw = [pkt[2 * i] * 256 + pkt[2 * i + 1] - 32768 for i in range(n)]
    out = {"raw": raw}
    if n >= 9:
        out.update(
            roll=raw[0] / 100.0,
            pitch=raw[1] / 100.0,
            yaw=raw[2] / 100.0,
            rc_roll=raw[3],
            rc_pitch=raw[4],
            rc_yaw=raw[5],
            rc_thr=raw[6],
            battery_v=raw[7] / 100.0,
            altitude_m=raw[8] / 100.0,
        )
    out["motors"] = raw[9:13] if n >= 13 else None
    return out


# --------------------------------------------------------------------------- link
class Link:
    """Shared state handling; subclasses provide the transport."""

    def __init__(self):
        self.lock = threading.Lock()
        self.latest = None          # last decoded dict
        self.last_rx = 0.0          # monotonic time of last packet
        self.rx_times = deque(maxlen=100)
        self.conn_status = "starting"
        self.running = True
        self.sticks = NEUTRAL_PACKET    # repeated every 50 ms
        self._oneshot = deque()         # button packets, each sent exactly once

    def set_sticks(self, rol=0, pit=0, yaw=0, thr=0):
        self.sticks = make_packet(rol, pit, yaw, thr)

    def press(self, button: int):
        """Queue a single button packet (sticks neutral)."""
        self._oneshot.append(make_packet(button=button))

    def _next_packet(self) -> bytes:
        try:
            return self._oneshot.popleft()
        except IndexError:
            return self.sticks

    def _store(self, pkt: bytes):
        # camera tag pose forwarded by the drone (tag_nav/): 20 bytes starting 'T'.
        # Telemetry is 18 or 36 bytes, so the length alone keeps the two apart.
        if len(pkt) == 20 and pkt[0] == 0x54:
            cb = getattr(self, "tag_callback", None)
            if cb is not None:
                cb(pkt, time.monotonic())
            return
        if len(pkt) < 18:
            return
        state = decode(pkt)
        now = time.monotonic()
        with self.lock:
            self.latest = state
            self.last_rx = now
            self.rx_times.append(now)

    def snapshot(self) -> dict:
        """Thread-safe copy of the current state plus link status."""
        now = time.monotonic()
        with self.lock:
            state = dict(self.latest) if self.latest else None
            age = now - self.last_rx if self.last_rx else None
            recent = [t for t in self.rx_times if now - t < 1.0]
        if state is None:
            status = "waiting"
        elif age > STALE_AFTER_S:
            status = "stale"
        else:
            status = "ok"
        return {
            "status": status,
            "rate_hz": len(recent),
            "age_s": age,
            "link": self.conn_status,
            "state": state,
        }

    def stop(self):
        self.running = False


class UdpLink(Link):
    """Wi-Fi firmware: UDP to the drone's AP."""

    def __init__(self, drone_ip: str, drone_port: int, local_port: int):
        super().__init__()
        self.addr = (drone_ip, drone_port)
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.sock.bind(("0.0.0.0", local_port))
        self.sock.settimeout(0.5)
        self.conn_status = f"udp {drone_ip}:{drone_port}"

    def start(self):
        threading.Thread(target=self._send_loop, daemon=True).start()
        threading.Thread(target=self._recv_loop, daemon=True).start()

    def _send_loop(self):
        while self.running:
            try:
                self.sock.sendto(self._next_packet(), self.addr)
                self.conn_status = f"udp {self.addr[0]}:{self.addr[1]}"
            except OSError as e:  # e.g. not on the pyDrone Wi-Fi yet
                self.conn_status = f"udp send failed: {e.strerror or e}"
            time.sleep(SEND_PERIOD_S)

    def _recv_loop(self):
        while self.running:
            try:
                pkt, src = self.sock.recvfrom(256)
            except socket.timeout:
                continue
            except OSError:
                time.sleep(0.1)
                continue
            if src[0] == self.addr[0]:
                self._store(pkt)


class BleLink(Link):
    """Bluetooth firmware: BLE central -> 'pyDrone' peripheral (Nordic UART)."""

    def __init__(self, name: str):
        super().__init__()
        self.name = name

    def start(self):
        threading.Thread(target=lambda: asyncio.run(self._run()), daemon=True).start()

    async def _run(self):
        try:
            from bleak import BleakClient, BleakScanner
        except ImportError:
            self.conn_status = "bleak not installed: pip install bleak"
            return
        while self.running:
            self.conn_status = f"scanning for BLE '{self.name}'"
            device = await BleakScanner.find_device_by_name(self.name, timeout=5.0)
            if device is None:
                continue
            self.conn_status = f"connecting to {device.address}"
            try:
                async with BleakClient(device) as client:
                    await client.start_notify(UART_TX_UUID, lambda _h, data: self._store(bytes(data)))
                    self.conn_status = "ble connected"
                    while self.running and client.is_connected:
                        await client.write_gatt_char(UART_RX_UUID, self._next_packet(), response=False)
                        await asyncio.sleep(SEND_PERIOD_S)
            except Exception as e:  # disconnects, timeouts, etc. -> rescan
                self.conn_status = f"ble error: {e}"
                await asyncio.sleep(1.0)


# --------------------------------------------------------------------------- terminal
def render_line(snap: dict, show_raw: bool = False) -> str:
    s = snap["state"]
    if s is None:
        return f"waiting for drone... [{snap['link']}]  (drone on & calibrated? controller off?)"
    if "roll" not in s:
        return f"short packet: {s['raw']}"
    motors = s["motors"]
    m = " ".join(f"{v:4d}" for v in motors) if motors else "  --   --   --   --"
    line = (
        f"ROL {s['roll']:+7.2f}°  PIT {s['pitch']:+7.2f}°  YAW {s['yaw']:+7.2f}°"
        f" | RC r{s['rc_roll']:+5d} p{s['rc_pitch']:+5d} y{s['rc_yaw']:+4d} t{s['rc_thr']:3d}"
        f" | BAT {s['battery_v']:4.2f}V | ALT {s['altitude_m']:+5.2f}m"
        f" | M1-4 {m} | {snap['rate_hz']:2d}Hz"
    )
    if snap["status"] == "stale":
        line += f"  STALE {snap['age_s']:.1f}s"
    if show_raw:
        line += f" | raw {s['raw']}"
    return line


# --------------------------------------------------------------------------- web
HTML_PAGE = r"""<!doctype html>
<html lang="en"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>pyDrone Telemetry</title>
<style>
:root{--bg:#f6f7f9;--card:#fff;--fg:#1b1f24;--mut:#6b7280;--line:#e3e6ea;--acc:#2563eb;
      --sky:#7cb7ef;--ground:#b08a5a;--ok:#16a34a;--warn:#d97706;--bad:#dc2626}
@media (prefers-color-scheme:dark){:root{--bg:#0f1115;--card:#181b21;--fg:#e6e8eb;--mut:#9aa1ab;
      --line:#2a2f37;--acc:#60a5fa;--sky:#2d5f8f;--ground:#6b5235}}
*{box-sizing:border-box}
body{margin:0;background:var(--bg);color:var(--fg);font:15px/1.4 -apple-system,system-ui,sans-serif;padding:16px}
h1{font-size:18px;margin:0 0 12px;display:flex;gap:10px;align-items:center}
.pill{font-size:12px;padding:2px 8px;border-radius:99px;background:var(--line);color:var(--mut)}
.pill.ok{background:var(--ok);color:#fff}.pill.stale{background:var(--warn);color:#fff}
.grid{display:grid;gap:12px;grid-template-columns:repeat(auto-fit,minmax(240px,1fr));max-width:1000px}
.card{background:var(--card);border:1px solid var(--line);border-radius:12px;padding:14px}
.card h2{font-size:12px;text-transform:uppercase;letter-spacing:.06em;color:var(--mut);margin:0 0 8px}
.row{display:flex;justify-content:space-between;padding:3px 0;font-variant-numeric:tabular-nums}
.row b{font-size:20px}
.bar{height:10px;background:var(--line);border-radius:6px;overflow:hidden;margin-top:4px}
.bar>i{display:block;height:100%;background:var(--acc);width:0;transition:width .1s}
svg{width:100%;max-width:240px;display:block;margin:auto}
.mut{color:var(--mut);font-size:12px}
</style></head><body>
<h1>pyDrone telemetry <span id="st" class="pill">connecting</span><span id="hz" class="mut"></span></h1>
<div class="grid">
  <div class="card"><h2>Attitude</h2>
    <svg viewBox="-100 -100 200 200">
      <defs><clipPath id="c"><circle r="95"/></clipPath></defs>
      <g clip-path="url(#c)"><g id="hor">
        <rect x="-300" y="-300" width="600" height="300" fill="var(--sky)"/>
        <rect x="-300" y="0" width="600" height="300" fill="var(--ground)"/>
        <line x1="-300" x2="300" y1="0" y2="0" stroke="#fff" stroke-width="2"/>
      </g></g>
      <circle r="95" fill="none" stroke="var(--line)" stroke-width="4"/>
      <path d="M-50 0h30l10 10 10-10h30" fill="none" stroke="#facc15" stroke-width="4"/>
    </svg>
    <div class="row"><span>Roll</span><b id="roll">--</b></div>
    <div class="row"><span>Pitch</span><b id="pitch">--</b></div>
    <div class="row"><span>Yaw</span><b id="yaw">--</b></div>
  </div>
  <div class="card"><h2>Power &amp; altitude</h2>
    <div class="row"><span>Battery</span><b id="bat">--</b></div>
    <div class="bar"><i id="batbar"></i></div>
    <div class="row" style="margin-top:10px"><span>Altitude</span><b id="alt">--</b></div>
    <h2 style="margin-top:14px">Motors</h2>
    <div id="motors" class="mut">not sent by this firmware</div>
  </div>
  <div class="card"><h2>Stick inputs (echoed by drone)</h2>
    <div class="row"><span>Roll</span><span id="rcr">--</span></div>
    <div class="row"><span>Pitch</span><span id="rcp">--</span></div>
    <div class="row"><span>Yaw</span><span id="rcy">--</span></div>
    <div class="row"><span>Throttle</span><span id="rct">--</span></div>
    <h2 style="margin-top:14px">Raw fields</h2>
    <div id="raw" class="mut" style="word-break:break-all">--</div>
  </div>
</div>
<script>
const $=id=>document.getElementById(id);
const f=(v,d=2)=>(v>=0?'+':'')+v.toFixed(d);
const es=new EventSource('/stream');
es.onmessage=e=>{
  const d=JSON.parse(e.data), s=d.state;
  $('st').textContent=d.status; $('st').className='pill '+d.status;
  $('hz').textContent=d.status==='ok'?d.rate_hz+' Hz':'';
  if(!s||s.roll===undefined) return;
  $('roll').textContent=f(s.roll)+'°'; $('pitch').textContent=f(s.pitch)+'°'; $('yaw').textContent=f(s.yaw)+'°';
  $('hor').setAttribute('transform',`rotate(${-s.roll}) translate(0 ${s.pitch*2})`);
  $('bat').textContent=s.battery_v.toFixed(2)+' V';
  const pct=Math.max(0,Math.min(1,(s.battery_v-3.3)/(4.2-3.3)));
  $('batbar').style.width=(pct*100)+'%';
  $('batbar').style.background=s.battery_v<3.1?'var(--bad)':s.battery_v<3.5?'var(--warn)':'var(--ok)';
  $('alt').textContent=s.altitude_m.toFixed(2)+' m';
  $('rcr').textContent=s.rc_roll; $('rcp').textContent=s.rc_pitch;
  $('rcy').textContent=s.rc_yaw; $('rct').textContent=s.rc_thr;
  $('raw').textContent=JSON.stringify(s.raw);
  if(s.motors){ $('motors').className='';
    $('motors').innerHTML=s.motors.map((m,i)=>`<div class="row"><span>M${i+1}</span><span>${m}</span></div>`).join(''); }
};
es.onerror=()=>{$('st').textContent='server offline';$('st').className='pill';};
</script></body></html>"""


def make_http_server(link: Link, port: int) -> ThreadingHTTPServer:
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *args):  # keep the terminal line clean
            pass

        def do_GET(self):
            if self.path == "/":
                body = HTML_PAGE.encode()
                self.send_response(200)
                self.send_header("Content-Type", "text/html; charset=utf-8")
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)
            elif self.path == "/stream":
                self.send_response(200)
                self.send_header("Content-Type", "text/event-stream")
                self.send_header("Cache-Control", "no-cache")
                self.end_headers()
                try:
                    while link.running:
                        msg = json.dumps(link.snapshot())
                        self.wfile.write(f"data: {msg}\n\n".encode())
                        self.wfile.flush()
                        time.sleep(0.1)
                except (BrokenPipeError, ConnectionResetError):
                    pass
            elif self.path == "/state":
                body = json.dumps(link.snapshot()).encode()
                self.send_response(200)
                self.send_header("Content-Type", "application/json")
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)
            else:
                self.send_error(404)

    server = ThreadingHTTPServer(("0.0.0.0", port), Handler)
    server.daemon_threads = True
    return server


# --------------------------------------------------------------------------- main
def main():
    ap = argparse.ArgumentParser(description="pyDrone telemetry viewer (laptop as controller)")
    ap.add_argument("--wifi", action="store_true", help="use UDP/Wi-Fi instead of BLE")
    ap.add_argument("--ble-name", default="pyDrone", help="BLE advertised name")
    ap.add_argument("--drone-ip", default="192.168.4.1")
    ap.add_argument("--port", type=int, default=2390, help="drone UDP port")
    ap.add_argument("--local-port", type=int, default=2390, help="local UDP port (0 = any)")
    ap.add_argument("--web", action="store_true", help="also serve browser view")
    ap.add_argument("--http-port", type=int, default=8080)
    ap.add_argument("--raw", action="store_true", help="append raw decoded fields")
    args = ap.parse_args()

    if args.wifi:
        link = UdpLink(args.drone_ip, args.port, args.local_port)
        target = f"{args.drone_ip}:{args.port} over Wi-Fi"
    else:
        link = BleLink(args.ble_name)
        target = f"BLE device '{args.ble_name}'"
    link.start()

    if args.web:
        server = make_http_server(link, args.http_port)
        threading.Thread(target=server.serve_forever, daemon=True).start()
        print(f"browser view: http://localhost:{args.http_port}")

    print(f"talking to {target} (Ctrl+C to quit)")
    try:
        while True:
            sys.stdout.write("\r" + render_line(link.snapshot(), args.raw) + "\x1b[K")
            sys.stdout.flush()
            time.sleep(0.1)
    except KeyboardInterrupt:
        pass
    finally:
        link.stop()
        print()


if __name__ == "__main__":
    main()
