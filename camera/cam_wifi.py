# cam_wifi.py: runs ON the ESP32-S3-CAM v1.2. The board makes its own Wi-Fi
# hotspot and streams the camera two ways at once:
#
#   UDP  port 5005: low-latency feed for the tracker (camera/dronecam.py on the PC).
#        The PC sends b"SUB" at least every 3 s. Each frame is one datagram:
#        b"DCAM" + seq:u32 + t_ms:u32 + w:u16 + h:u16 (little endian) + JPEG bytes.
#        A lost frame is simply skipped, so there are no TCP retransmit stalls.
#   HTTP port 80:   browser preview  http://192.168.4.1/   /stream (MJPEG)  /snapshot.jpg  /status
#
# Wi-Fi "DroneCam-545", password "touchgo545", channel 11. main.py starts this at boot.
# To watch: python camera/dronecam.py --view  (smooth; the TCP browser page is ~10 fps).
#
# Speed notes (measured on this board, grayscale, full field of view):
#   The OV3660 frame rate scales with XCLK. 40 MHz is overclocked (rated ~24 MHz),
#   but the images were checked and are clean.
#   HQVGA 240x176 @40 MHz ~44 fps (12.8 ms encode)  <- default, full FOV
#   QQVGA 160x120 @40 MHz ~44 fps ( 6.1 ms)         full FOV, fewer pixels
#   QVGA  320x240 @40 MHz ~20 fps (23 ms)           slow sensor mode
#   R240X240      @40 MHz ~49 fps (17 ms)           center CROP (narrower FOV)
#   Hardware JPEG does not work on this board; the ESP32 encodes in software.
import asyncio
import gc
import socket
import struct
import time

import jpeg
import network
from camera import Camera, PixelFormat, FrameSize, GrabMode

from cam_usb import PINS  # shared, verified pin map

SSID = "DroneCam-545"
PASSWORD = "touchgo545"  # WPA2, must be >= 8 chars
# Channel 11 on purpose. The 40 MHz camera clock has harmonics at 2400/2440/2480 MHz,
# and 2440 sits inside channel 6: on ch6 the stream died completely (0 frames).
# Measured ch11: 42.9 fps, 0.3% lost; ch1: 43.2 fps, 0% lost. Don't use 5-7.
CHANNEL = 11
SIZE = "HQVGA"
XCLK_MHZ = 40
GRAY = True  # AprilTags only need luma; also halves the JPEG size
QUALITY = 60
HTTP_PORT = 80
UDP_PORT = 5005
SUB_TIMEOUT_MS = 3000
MAGIC = b"DCAM"


def start_ap(ssid=SSID, password=PASSWORD, channel=CHANNEL):
    ap = network.WLAN(network.AP_IF)
    ap.active(True)
    ap.config(essid=ssid, password=password, authmode=network.AUTH_WPA2_PSK,
              channel=channel, max_clients=4)
    try:
        ap.config(pm=network.WLAN.PM_NONE)  # no Wi-Fi power save: lower latency
    except Exception:
        pass
    t = time.ticks_ms()
    while not ap.active() and time.ticks_diff(time.ticks_ms(), t) < 5000:
        time.sleep_ms(100)
    return ap


# Resources live at module level so they can be released even when Ctrl-C lands
# while the event loop is idle (then no coroutine `finally` runs).
_res = {"cam": None, "udp": None, "listen": None}


def _release():
    for key, fn in (("listen", "close"), ("cam", "deinit"), ("udp", "close")):
        obj, _res[key] = _res[key], None
        if obj:
            try:
                getattr(obj, fn)()
            except Exception:
                pass


async def serve_http(handler, port):
    """Minimal accept loop. asyncio.start_server is not used because its listening
    socket is never released after a Ctrl-C (the next run() hits EADDRINUSE)."""
    ls = socket.socket()
    _res["listen"] = ls
    ls.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    ls.bind(("0.0.0.0", port))
    ls.listen(4)
    ls.setblocking(False)
    while True:
        try:
            c, addr = ls.accept()
        except OSError:
            await asyncio.sleep_ms(10)
            continue
        c.setblocking(False)
        try:
            c.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        except OSError:
            pass
        s = asyncio.StreamWriter(c, {"peername": addr})
        asyncio.create_task(handler(s, s))


class Streamer:
    def __init__(self, size, quality, gray, xclk_mhz, vflip, hmirror):
        pins = dict(PINS)
        pins["xclk_freq"] = xclk_mhz * 1_000_000
        self.cam = Camera(pixel_format=PixelFormat.GRAYSCALE if gray else PixelFormat.RGB565,
                          frame_size=getattr(FrameSize, size), fb_count=2,
                          grab_mode=GrabMode.LATEST, **pins)
        _res["cam"] = self.cam
        self.cam.set_vflip(vflip)
        self.cam.set_hmirror(hmirror)
        self.w, self.h = self.cam.get_pixel_width(), self.cam.get_pixel_height()
        self.enc = jpeg.Encoder(pixel_format="GRAY" if gray else "RGB565_BE",
                                quality=quality, width=self.w, height=self.h)
        self.frame = None
        self.seq = 0
        self.fps = 0.0
        self.viewers = 0  # HTTP /stream clients
        self.want_snapshot = False
        self.subs = {}  # UDP subscriber addr -> last SUB time (ms)
        self.udp = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        _res["udp"] = self.udp
        self.udp.bind(("0.0.0.0", UDP_PORT))
        self.udp.setblocking(False)
        self.udp_sent = 0
        self.udp_err = 0
        self.http_frames = 0  # frames actually handed to browser clients
        self.ack_fps = 0.0    # receive rate reported by the PC in its keepalive (UDP)
        self.http_fps = 0.0   # = frames the browser really received per second

    def _poll_subs(self):
        now = time.ticks_ms()
        while True:
            try:
                data, addr = self.udp.recvfrom(64)
            except OSError:
                break
            if data.startswith(b"SUB"):
                self.subs[addr] = now
                try:  # "SUB 41.9": the PC's measured receive rate
                    self.ack_fps = float(data[4:]) if len(data) > 4 else self.ack_fps
                except ValueError:
                    pass
            elif data.startswith(b"UNSUB"):
                self.subs.pop(addr, None)
        for addr, t in list(self.subs.items()):
            if time.ticks_diff(now, t) > SUB_TIMEOUT_MS:
                del self.subs[addr]

    async def producer(self):
        t0, n = time.ticks_ms(), 0
        http0 = 0
        hdr = bytearray(16)
        hdr[0:4] = MAGIC
        while True:
            self._poll_subs()
            if not self.subs and self.viewers == 0 and not self.want_snapshot:
                self.fps = self.http_fps = 0.0
                await asyncio.sleep_ms(20)
                continue
            img = self.cam.capture()  # waits for the next sensor frame (DMA, double-buffered)
            t_ms = time.ticks_ms()
            jpg = self.enc.encode(img)
            self.seq += 1
            self.frame = jpg
            self.want_snapshot = False
            if self.subs:
                struct.pack_into("<IIHH", hdr, 4, self.seq, t_ms, self.w, self.h)
                pkt = hdr + jpg
                for addr in self.subs:
                    try:
                        self.udp.sendto(pkt, addr)
                        self.udp_sent += 1
                    except OSError:
                        self.udp_err += 1  # Wi-Fi TX queue full: drop this frame
            n += 1
            if n % 10 == 0:
                gc.collect()  # small, frequent collections (~2 ms) instead of big pauses
            dt = time.ticks_diff(time.ticks_ms(), t0)
            if dt >= 1000:
                self.fps = n * 1000 / dt
                self.http_fps = (self.http_frames - http0) * 1000 / dt
                http0 = self.http_frames
                t0, n = time.ticks_ms(), 0
            await asyncio.sleep_ms(0)  # let HTTP clients send

    async def next_frame(self, last_seq, timeout_ms=3000):
        t = time.ticks_ms()
        while self.seq == last_seq:
            if time.ticks_diff(time.ticks_ms(), t) > timeout_ms:
                return last_seq, None
            await asyncio.sleep_ms(2)
        return self.seq, self.frame


PAGE = b"""<!doctype html><html><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1"><title>DroneCam</title>
<style>body{margin:0;background:#111;color:#ddd;font:14px system-ui;display:flex;
flex-direction:column;align-items:center;justify-content:center;height:100vh}
img{max-width:96vw;max-height:88vh;min-width:min(720px,96vw)}#s{margin-top:8px;opacity:.7}
a{color:#8cf}</style></head><body><img src="/stream">
<div id="s">DroneCam browser preview (TCP: stalls on a lossy link; for smooth video use <code>python camera/dronecam.py --view</code>) &middot; <a href="/snapshot.jpg">snapshot</a> &middot; <span id="f"></span></div>
<script>setInterval(()=>fetch('/status').then(r=>r.text()).then(t=>f.textContent=t).catch(()=>{}),1000)</script>
</body></html>"""


def make_handler(st):
    async def send(w, code, ctype, body):
        w.write(b"HTTP/1.1 %d OK\r\nContent-Type: %s\r\nContent-Length: %d\r\n"
                b"Cache-Control: no-cache\r\nConnection: close\r\n\r\n" % (code, ctype, len(body)) + body)
        await w.drain()

    async def handle(r, w):
        try:
            req = await r.readline()
            while True:  # skip request headers
                line = await r.readline()
                if not line or line == b"\r\n":
                    break
            parts = req.split()
            path = parts[1] if len(parts) > 1 else b"/"
            if path == b"/":
                await send(w, 200, b"text/html", PAGE)
            elif path.startswith(b"/status"):
                # "delivered" numbers are what actually arrived, not what was sent
                msg = ("camera %.1f fps %dx%d | delivered: UDP %.1f fps (%d client), browser %.1f fps (%d)"
                       % (st.fps, st.w, st.h, st.ack_fps, len(st.subs), st.http_fps, st.viewers))
                await send(w, 200, b"text/plain", msg.encode())
            elif path.startswith(b"/snapshot"):
                st.want_snapshot = True
                _, jpg = await st.next_frame(st.seq)
                if jpg:
                    await send(w, 200, b"image/jpeg", jpg)
                else:
                    await send(w, 503, b"text/plain", b"no frame")
            elif path.startswith(b"/stream"):
                st.viewers += 1
                try:
                    w.write(b"HTTP/1.1 200 OK\r\nCache-Control: no-cache\r\nConnection: close\r\n"
                            b"Content-Type: multipart/x-mixed-replace; boundary=frame\r\n\r\n")
                    await w.drain()
                    seq = -1
                    while True:
                        seq, jpg = await st.next_frame(seq)
                        if jpg is None:
                            continue
                        # one write per frame (header + JPEG + CRLF) so it leaves in as few segments as possible
                        w.write(b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: %d\r\n\r\n" % len(jpg)
                                + jpg + b"\r\n")
                        await w.drain()
                        st.http_frames += 1
                finally:
                    st.viewers -= 1
            else:
                await send(w, 404, b"text/plain", b"not found")
        except OSError:
            pass  # client went away
        finally:
            try:
                w.close()
                await w.wait_closed()
            except OSError:
                pass

    return handle


async def main(size=SIZE, quality=QUALITY, gray=GRAY, xclk_mhz=XCLK_MHZ, vflip=False, hmirror=False,
               channel=CHANNEL):
    ap = start_ap(channel=channel)
    ip = ap.ifconfig()[0]
    st = Streamer(size, quality, gray, xclk_mhz, vflip, hmirror)
    print("DroneCam: Wi-Fi '%s' (pw '%s') ch %d. UDP %s:%d, preview http://%s/  [%dx%d %s q%d xclk %dMHz]"
          % (SSID, PASSWORD, channel, ip, UDP_PORT, ip, st.w, st.h, "gray" if gray else "color", quality, xclk_mhz))
    asyncio.create_task(serve_http(make_handler(st), HTTP_PORT))
    await st.producer()


def run(**kw):
    _release()  # leftovers from a run that was interrupted
    try:
        asyncio.run(main(**kw))
    finally:
        _release()
        asyncio.new_event_loop()
