"""PC-side UDP receiver for the ESP32-S3-CAM (cam_wifi.py on the board).

Join Wi-Fi "DroneCam-545" first. Use it from your tracking code:

    from dronecam import DroneCam
    cam = DroneCam()                      # starts a background receive thread
    while True:
        f = cam.wait(timeout=1.0)         # newest frame, or None on timeout
        if f is None: continue
        gray = f.decode()                 # numpy uint8 HxW (needs opencv-python)
        ... detect the AprilTag in `gray` ...

Or run it on its own to check the link:
    python camera/dronecam.py             # prints fps / lost frames every second
    python camera/dronecam.py --view      # live view + AprilTag readout at http://localhost:8081
    python camera/dronecam.py --show      # OpenCV window instead (needs opencv-python)

The newest frame always wins. Old frames are dropped rather than queued, so the
tracker never falls behind.
"""
import argparse
import os
import socket
import struct
import subprocess
import sys
import threading
import time

MAGIC = b"DCAM"
HDR = struct.Struct("<4sIIHH")  # magic, seq, board t_ms, w, h


class Frame:
    __slots__ = ("seq", "t_board_ms", "w", "h", "jpeg", "t_recv")

    def __init__(self, seq, t_board_ms, w, h, jpeg, t_recv):
        self.seq, self.t_board_ms, self.w, self.h, self.jpeg, self.t_recv = seq, t_board_ms, w, h, jpeg, t_recv

    def decode(self, gray=True):
        """Decode to a numpy array (needs opencv-python)."""
        import cv2
        import numpy as np
        return cv2.imdecode(np.frombuffer(self.jpeg, np.uint8),
                            cv2.IMREAD_GRAYSCALE if gray else cv2.IMREAD_COLOR)


class DroneCam:
    def __init__(self, host="192.168.4.1", port=5005):
        self.addr = (host, port)
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 1 << 20)
        self.sock.bind(("0.0.0.0", 0))
        self.sock.settimeout(0.25)
        self.cond = threading.Condition()
        self.latest = None
        self.received = 0
        self.lost = 0
        self.running = True
        self._last_sub = 0.0
        self._sub_count = 0
        self.rx_fps = 0.0  # frames actually received per second (measured here)
        threading.Thread(target=self._rx, daemon=True).start()

    def _subscribe(self):
        # Keepalive twice a second. It carries our measured receive rate so the
        # board's /status can show what really arrives. (A per-frame reply was
        # tried and made the link much worse: 67% loss.)
        now = time.time()
        dt = now - self._last_sub
        if dt > 0.5:
            if self._last_sub:
                self.rx_fps = (self.received - self._sub_count) / dt
            self._sub_count = self.received
            try:
                self.sock.sendto(b"SUB %.1f" % self.rx_fps, self.addr)
            except OSError:
                pass  # not on the DroneCam Wi-Fi yet; keep trying
            self._last_sub = now

    def _rx(self):
        last_seq = None
        while self.running:
            self._subscribe()
            try:
                data, _ = self.sock.recvfrom(65535)
            except (socket.timeout, OSError):
                continue
            if len(data) < HDR.size or not data.startswith(MAGIC):
                continue
            _, seq, t_ms, w, h = HDR.unpack_from(data)
            if last_seq is not None:
                if seq < last_seq:  # board restarted
                    last_seq = None
                elif seq > last_seq + 1:
                    self.lost += seq - last_seq - 1
            last_seq = seq
            f = Frame(seq, t_ms, w, h, data[HDR.size:], time.time())
            with self.cond:
                self.latest = f
                self.received += 1
                self.cond.notify_all()

    def read(self):
        """Newest frame so far (may repeat), or None."""
        return self.latest

    def wait(self, timeout=1.0):
        """Block until a frame newer than the last one returned arrives."""
        with self.cond:
            prev = getattr(self, "_given", None)
            self.cond.wait_for(lambda: self.latest is not None and self.latest is not prev, timeout)
            f = self.latest if self.latest is not prev else None
            self._given = f or prev
            return f

    def close(self):
        self.running = False
        try:
            self.sock.sendto(b"UNSUB", self.addr)
        except OSError:
            pass


PAGE = b"""<!doctype html><html><head><meta charset="utf-8"><title>DroneCam (UDP)</title>
<style>body{margin:0;background:#111;color:#ddd;font:14px system-ui;display:flex;flex-direction:column;
align-items:center;justify-content:center;height:100vh}img{height:80vh;image-rendering:pixelated}
#s{margin-top:8px;opacity:.8;font-family:monospace}</style></head><body><img src="/stream">
<div id="s"></div><script>setInterval(()=>fetch('/stats').then(r=>r.text()).then(t=>s.textContent=t),500)</script>
</body></html>"""


def serve_view(cam, port, stats):
    """Serve the UDP feed to a browser at http://localhost:<port>/ (stdlib only)."""
    import http.server, socketserver

    class H(http.server.BaseHTTPRequestHandler):
        def log_message(self, *a):
            pass

        def _send(self, ctype, body):
            self.send_response(200)
            self.send_header("Content-Type", ctype)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-cache")
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            if self.path == "/":
                self._send("text/html", PAGE)
            elif self.path == "/stats":
                self._send("text/plain", stats[0].encode())
            elif self.path == "/stream":
                self.send_response(200)
                self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=f")
                self.end_headers()
                last = None
                try:
                    while cam.running:
                        f = cam.latest
                        if f is None or f is last:
                            time.sleep(0.003)
                            continue
                        last = f
                        self.wfile.write(b"--f\r\nContent-Type: image/jpeg\r\nContent-Length: %d\r\n\r\n" % len(f.jpeg)
                                         + f.jpeg + b"\r\n")
                except OSError:
                    pass
            else:
                self.send_error(404)

    srv = socketserver.ThreadingTCPServer(("127.0.0.1", port), H)
    srv.daemon_threads = True
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    return srv


def main():
    ap = argparse.ArgumentParser(description="DroneCam UDP receiver / link test")
    ap.add_argument("--host", default="192.168.4.1")
    ap.add_argument("--port", type=int, default=5005)
    ap.add_argument("--show", action="store_true", help="show frames in a window (needs opencv-python)")
    ap.add_argument("--view", action="store_true", help="live view with AprilTag detection at http://localhost:8081")
    ap.add_argument("--no-tags", action="store_true", help="plain video only (no extra packages needed)")
    ap.add_argument("--tag-size", type=float, default=0.160, help="edge of the BLACK square, m (default 0.160)")
    ap.add_argument("--id", type=int, default=0, help="tag id to track")
    ap.add_argument("--view-port", type=int, default=8081)
    ap.add_argument("--seconds", type=float, default=0, help="stop after N seconds (0 = run until Ctrl-C)")
    args = ap.parse_args()

    if args.view and not args.no_tags:
        try:
            import tag_view
        except ImportError:  # this Python lacks the packages: rerun with camera/.venv
            here = os.path.dirname(os.path.abspath(__file__))
            py = os.path.join(here, ".venv", "Scripts", "python.exe")
            if os.path.exists(py) and os.path.abspath(sys.executable).lower() != py.lower():
                try:
                    sys.exit(subprocess.call([py, os.path.abspath(__file__)] + sys.argv[1:]))
                except KeyboardInterrupt:
                    sys.exit(0)
            print("No tag detection: camera/.venv is missing (see README). Showing plain video.")
            args.no_tags = True

    cam = DroneCam(args.host, args.port)
    stats = ["waiting for frames..."]
    if args.view:
        import webbrowser
        if args.no_tags:
            serve_view(cam, args.view_port, stats)
        else:
            tag_view.serve(cam, args.view_port, args.tag_size, args.id)
        webbrowser.open("http://localhost:%d/" % args.view_port)
    if args.show:
        import cv2
    t_end = time.time() + args.seconds if args.seconds else None
    t0, n0, l0 = time.time(), 0, 0
    total_t0 = time.time()
    print("Listening for DroneCam on %s:%d ... (join Wi-Fi DroneCam-545)" % (args.host, args.port))
    try:
        while t_end is None or time.time() < t_end:
            f = cam.wait(0.5)
            if f and args.show:
                img = f.decode()
                if img is not None:
                    cv2.imshow("DroneCam", cv2.resize(img, (img.shape[1] * 3, img.shape[0] * 3),
                                                      interpolation=cv2.INTER_NEAREST))
                if cv2.waitKey(1) == 27:
                    break
            if time.time() - t0 >= 1.0:
                dt = time.time() - t0
                fr, lo = cam.received - n0, cam.lost - l0
                size = len(cam.latest.jpeg) if cam.latest else 0
                res = "%dx%d" % (cam.latest.w, cam.latest.h) if cam.latest else "-"
                stats[0] = "%5.1f fps received  lost %2d  %s  %5d B/frame" % (fr / dt, lo, res, size)
                print(stats[0])
                t0, n0, l0 = time.time(), cam.received, cam.lost
    except KeyboardInterrupt:
        pass
    finally:
        cam.close()
        el = time.time() - total_t0
        print("TOTAL: %d frames in %.1f s = %.1f fps avg, %d lost (%.1f%%)" % (
            cam.received, el, cam.received / el if el else 0, cam.lost,
            100.0 * cam.lost / max(1, cam.received + cam.lost)))


if __name__ == "__main__":
    main()
