"""PC-side live viewer for the ESP32-S3-CAM over USB.

Starts cam_usb.run() on the board, reads the JPEG frames it streams over USB,
and serves them as an MJPEG stream you can watch in a browser.

    python camera/cam_viewer.py                 # auto-detects the port, opens the browser
    python camera/cam_viewer.py --port COM9 --size HVGA --quality 25 --vflip

Pages:  http://localhost:8080/  (live view)   /stream (raw MJPEG)   /snapshot.jpg
Needs only pyserial. Ctrl-C to quit (this also stops the stream on the board).
"""
import argparse
import http.server
import socketserver
import threading
import time
import webbrowser

import serial
import serial.tools.list_ports

MAGIC = b"\xaa\x55FRM"
ESPRESSIF_VID = 0x303A


class FrameSource:
    """Reads MAGIC + len + JPEG frames from the board on a background thread."""

    def __init__(self, port, size, quality, vflip, hmirror):
        self.ser = serial.Serial(port, 115200, timeout=0.5)
        self.cond = threading.Condition()
        self.frame = None
        self.seq = 0
        self.fps = 0.0
        self.running = True
        self._start_board(size, quality, vflip, hmirror)
        threading.Thread(target=self._reader, daemon=True).start()

    def _start_board(self, size, quality, vflip, hmirror):
        self.ser.write(b"\r\x03\x03")  # stop whatever is running, back to the REPL
        time.sleep(0.5)
        self.ser.reset_input_buffer()
        cmd = "import cam_usb; cam_usb.run(%r, %d, %r, %r)\r" % (size, quality, vflip, hmirror)
        self.ser.write(cmd.encode())

    def _reader(self):
        buf = bytearray()
        t0, n = time.time(), 0
        while self.running:
            buf += self.ser.read(self.ser.in_waiting or 1)
            while True:
                i = buf.find(MAGIC)
                if i < 0:
                    if len(buf) > 4096:  # no header yet: show board text (errors, REPL)
                        print(buf[:-len(MAGIC)].decode(errors="replace"), end="")
                        del buf[:-len(MAGIC)]
                    break
                if i > 0:
                    text = buf[:i].decode(errors="replace").strip()
                    if text and not text.startswith(">>> import cam_usb"):
                        print("[board]", text)
                    del buf[:i]
                if len(buf) < 9:
                    break
                n_bytes = int.from_bytes(buf[5:9], "little")
                if n_bytes > 2_000_000:  # corrupt header: skip it
                    del buf[:len(MAGIC)]
                    continue
                if len(buf) < 9 + n_bytes:
                    break
                jpg = bytes(buf[9:9 + n_bytes])
                del buf[:9 + n_bytes]
                with self.cond:
                    self.frame, self.seq = jpg, self.seq + 1
                    self.cond.notify_all()
                n += 1
                if time.time() - t0 >= 1.0:
                    self.fps = n / (time.time() - t0)
                    t0, n = time.time(), 0

    def wait_frame(self, last_seq, timeout=2.0):
        with self.cond:
            self.cond.wait_for(lambda: self.seq != last_seq, timeout)
            return self.seq, self.frame

    def close(self):
        self.running = False
        time.sleep(0.6)
        self.ser.write(b"\x03\x03")  # Ctrl-C: stop cam_usb.run() on the board
        time.sleep(0.2)
        self.ser.close()


PAGE = b"""<!doctype html><html><head><meta charset="utf-8"><title>ESP32-S3-CAM</title>
<style>body{margin:0;background:#111;color:#ddd;font:14px system-ui;display:flex;
flex-direction:column;align-items:center;justify-content:center;height:100vh}
img{max-width:95vw;max-height:88vh;image-rendering:auto;width:auto;min-width:640px}
#s{margin-top:8px;opacity:.7}</style></head><body>
<img src="/stream"><div id="s">ESP32-S3-CAM live (USB) &middot; <a style="color:#8cf" href="/snapshot.jpg">snapshot</a> &middot; <span id="f"></span></div>
<script>setInterval(()=>fetch('/fps').then(r=>r.text()).then(t=>f.textContent=t),1000)</script>
</body></html>"""


def make_handler(src):
    class Handler(http.server.BaseHTTPRequestHandler):
        def log_message(self, *a):
            pass

        def do_GET(self):
            if self.path == "/":
                self._send(200, "text/html", PAGE)
            elif self.path == "/fps":
                self._send(200, "text/plain", ("%.1f fps" % src.fps).encode())
            elif self.path.startswith("/snapshot"):
                _, jpg = src.wait_frame(-1, 0)
                if jpg:
                    self._send(200, "image/jpeg", jpg)
                else:
                    self._send(503, "text/plain", b"no frame yet")
            elif self.path == "/stream":
                self.send_response(200)
                self.send_header("Cache-Control", "no-cache")
                self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
                self.end_headers()
                seq = -1
                try:
                    while src.running:
                        seq, jpg = src.wait_frame(seq)
                        if not jpg:
                            continue
                        self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: %d\r\n\r\n" % len(jpg))
                        self.wfile.write(jpg + b"\r\n")
                except (ConnectionError, OSError):
                    pass  # browser tab closed
            else:
                self._send(404, "text/plain", b"not found")

        def _send(self, code, ctype, body):
            self.send_response(code)
            self.send_header("Content-Type", ctype)
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

    return Handler


def find_port():
    for p in serial.tools.list_ports.comports():
        if p.vid == ESPRESSIF_VID:
            return p.device
    raise SystemExit("No ESP32 found on USB. Plug it in or pass --port COMx.")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", help="serial port (default: auto-detect Espressif USB)")
    ap.add_argument("--size", default="QVGA", choices=["QQVGA", "QVGA", "HVGA", "VGA"])
    ap.add_argument("--quality", type=int, default=40,
                    help="JPEG quality 1-100 (USB caps ~13 KB/s, so lower = more fps)")
    ap.add_argument("--vflip", action="store_true", help="flip image vertically")
    ap.add_argument("--hmirror", action="store_true", help="mirror image horizontally")
    ap.add_argument("--http-port", type=int, default=8080)
    ap.add_argument("--no-browser", action="store_true")
    args = ap.parse_args()

    port = args.port or find_port()
    print("Starting camera on", port, "...")
    src = FrameSource(port, args.size, args.quality, args.vflip, not args.hmirror)
    if src.wait_frame(0, 10)[1] is None:
        src.close()
        raise SystemExit("No frames from the board. Is cam_usb.py uploaded? "
                         "(mpremote connect %s fs cp camera/cam_usb.py :cam_usb.py)" % port)

    server = socketserver.ThreadingTCPServer(("127.0.0.1", args.http_port), make_handler(src))
    server.daemon_threads = True
    url = "http://localhost:%d/" % args.http_port
    print("Streaming. Open", url, " (Ctrl-C to quit)")
    if not args.no_browser:
        webbrowser.open(url)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        server.server_close()
        src.close()
        print("Stopped.")


if __name__ == "__main__":
    main()
