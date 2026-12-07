"""Live camera view with AprilTag detection, for checking its accuracy.

    python dronecam.py --view            (opens this; join Wi-Fi DroneCam-545 first)

Detection is the board's own code (firmware/tagcore.dll), or pupil-apriltags if that isn't built. The page shows the tag
outline, the camera position relative to the tag, how much it jitters, a "zero here" button
for ruler tests, and a one-step distance calibration (written to calib.json).
"""
import collections
import http.server
import json
import math
import os
import socketserver
import threading
import time

import cv2
import numpy as np

import tag_pose

SCALE = 4


class Tracker:
    def __init__(self, cam, tag_size_m=0.160, target_id=0):
        self.cam, self.tag_size, self.target_id = cam, tag_size_m, target_id
        self.tp = None
        self.cond = threading.Condition()
        self.jpeg, self.n = None, 0
        self.lock = threading.Lock()
        self.hist = collections.deque(maxlen=400)  # (time, found, x, y, z, yaw)
        self.state = {"fps": 0}
        threading.Thread(target=self._run, daemon=True).start()

    def _run(self):
        last = None
        while self.cam.running:
            f = self.cam.latest
            if f is None or f is last:
                time.sleep(0.002)
                continue
            last = f
            gray = f.decode()
            if gray is None:
                continue
            h, w = gray.shape
            with self.lock:
                if self.tp is None or self.tp.wh != (w, h):
                    self.tp = tag_pose.best_tag_pose(self.tag_size, w, h, self.target_id)
                    self.tp.wh = (w, h)
                t0 = time.perf_counter()
                r, dets = self.tp.process(gray)
                ms = (time.perf_counter() - t0) * 1000
            self._publish(gray, r, dets, ms)

    def _publish(self, gray, r, dets, ms):
        now = time.time()
        self.hist.append((now, r is not None) + ((r["x"], r["y"], r["z"], r["yaw"]) if r else (0, 0, 0, 0)))
        rec = [q for q in self.hist if now - q[0] <= 1.0]
        good = np.array([q[2:] for q in rec if q[1]])
        s = {"found": r is not None, "fps": len(rec), "seen": 100 * len(good) / max(1, len(rec)), "ms": ms,
             "calibrated": self.tp.calibrated, "tag_mm": self.tag_size * 1000, "id": self.target_id, "det": self.tp.name,
             "other": [int(d.tag_id) for d in dets if d.tag_id != self.target_id]}
        if r:
            yaw = np.degrees(np.unwrap(np.radians(good[:, 3])))
            t = r["t"] * 100
            s.update(now=[r["x"] * 100, r["y"] * 100, r["z"] * 100, r["yaw"]],
                     avg=[*(good[:, :3].mean(0) * 100), float((yaw.mean() + 180) % 360 - 180)],
                     jit=[*(good[:, :3].std(0) * 100), yaw.std()],
                     right=t[0], up=-t[1], dist=t[2], q=float(r["quality"]),
                     tilt=[r["tilt_about_right"], r["tilt_about_up"]])
            s = json.loads(json.dumps(s, default=float))
        vis = cv2.cvtColor(cv2.resize(gray, None, fx=SCALE, fy=SCALE, interpolation=cv2.INTER_LINEAR), cv2.COLOR_GRAY2BGR)
        h, w = vis.shape[:2]
        cv2.drawMarker(vis, (w // 2, h // 2), (160, 160, 160), cv2.MARKER_CROSS, 40, 1, cv2.LINE_AA)
        if r:
            c = np.round(r["corners"] * SCALE * 16).astype(np.int32)  # 4 fractional bits
            cv2.polylines(vis, [c.reshape(-1, 1, 2)], True, (80, 230, 80), 2, cv2.LINE_AA, 4)
            cv2.line(vis, c[3].tolist(), c[2].tolist(), (60, 160, 255), 4, cv2.LINE_AA, 4)  # tag's top edge
            ctr = tuple(np.round(r["center"] * SCALE).astype(int).tolist())
            cv2.circle(vis, ctr, 5, (80, 230, 80), -1, cv2.LINE_AA)
            cv2.line(vis, (w // 2, h // 2), ctr, (80, 230, 80), 1, cv2.LINE_AA)
        j = cv2.imencode(".jpg", vis, [cv2.IMWRITE_JPEG_QUALITY, 85])[1].tobytes()
        with self.cond:
            self.state, self.jpeg, self.n = s, j, self.n + 1
            self.cond.notify_all()

    def calibrate(self, true_cm):
        """One-step focal calibration: lens-to-tag distance measured with a tape measure."""
        now = time.time()
        with self.lock:
            s = self.state
            if self.tp is None or not s.get("found") or now - self.hist[-1][0] > 1:
                return "No tag in view."
            if not 15 <= true_cm <= 300:
                return "Enter a distance between 15 and 300 cm."
            if s["seen"] < 90 or s["jit"][2] > 0.03 * s["avg"][2]:
                return "Hold the camera still first."
            if math.hypot(s["right"], s["up"]) > 0.2 * s["dist"] or max(map(abs, s["tilt"])) > 12:
                return "Put the tag in the middle of the picture, camera facing it squarely."
            k = true_cm / s["avg"][2]
            K = self.tp.K.copy()
            K[0, 0] *= k
            K[1, 1] *= k
            w, h = self.tp.wh
            with open(tag_pose.CALIB_FILE, "w") as f:
                json.dump({"width": w, "height": h, "K": K.tolist(), "dist": self.tp.dist.ravel().tolist(),
                           "method": "single distance, %.1f cm, %g mm tag" % (true_cm, self.tag_size * 1000)}, f, indent=1)
            self.tp = None  # reload
            self.hist.clear()
            fov = 2 * math.degrees(math.atan(w / 2 / K[0, 0]))
            return "Saved. Focal length %.1f px, %.1f deg wide. Now check it at another distance." % (K[0, 0], fov)


PAGE = """<!doctype html><html><head><meta charset="utf-8"><title>DroneCam tag view</title><style>
*{box-sizing:border-box}body{margin:0;background:#111;color:#ddd;font:15px system-ui;display:flex;flex-wrap:wrap;gap:20px;padding:16px}
#v{flex:3 1 480px;min-width:0}#v img{width:100%;max-height:92vh;object-fit:contain}#p{flex:1 1 330px}
table{border-collapse:collapse;width:100%;font-variant-numeric:tabular-nums}td,th{padding:5px 6px;text-align:right;border-bottom:1px solid #333}
td:first-child,th:first-child{text-align:left}th{color:#aaa;font-weight:500;font-size:13px}.b{font-size:22px;font-weight:600}
#st{padding:8px 10px;border-radius:6px;margin-bottom:10px;font-weight:600;background:#5a2323}#st.ok{background:#1f4d2b}
button,input{font:inherit;background:#2a2a2a;color:#eee;border:1px solid #555;border-radius:5px;padding:5px 10px}input{width:80px}
h3{margin:18px 0 6px;font-size:15px}.n{color:#aaa;font-size:13px;margin:6px 0}</style></head><body>
<div id="v"><img src="/stream" alt="camera"></div><div id="p"><div id="st">Waiting for the camera...</div>
<table><tr><th>Camera vs. tag</th><th>now</th><th>1 s average</th><th>jitter</th><th>from zero</th></tr>
<tr><td>x, tag's right (cm)</td><td class="b"></td><td></td><td></td><td></td></tr>
<tr><td>y, tag's top (cm)</td><td class="b"></td><td></td><td></td><td></td></tr>
<tr><td>z, height (cm)</td><td class="b"></td><td></td><td></td><td></td></tr>
<tr><td>yaw (deg)</td><td class="b"></td><td></td><td></td><td></td></tr></table>
<p><button id="z">Zero here</button> <span class="n">then move the camera by a measured amount</span></p>
<div class="n" id="o"></div><div class="n" id="i"></div>
<h3>Distance calibration</h3><div class="n" id="cs"></div>
<div>Lens to paper: <input id="d" type="number" step="0.1" value="60"> cm <button id="c">Calibrate</button></div>
<div class="n" id="m">Face the tag squarely, centred, held still, and measure with a tape.</div></div>
<script>
const $=i=>document.getElementById(i),rows=[...document.querySelectorAll('tr')].slice(1);let S={},Z=null;
$('z').onclick=()=>{if(S.found)Z=S.avg.slice()};
$('c').onclick=async()=>{$('m').textContent=await (await fetch('/calibrate?cm='+$('d').value,{method:'POST'})).text();Z=null};
const f=(v,s)=>(s&&v>=0?'+':'')+v.toFixed(1);
setInterval(async()=>{try{S=await (await fetch('/state')).json()}catch(e){S={fps:0}}
$('st').className=S.found?'ok':'';
$('st').textContent=!S.fps?'No video. Is this PC on Wi-Fi DroneCam-545?':S.found?'Tag '+S.id+' found':'Tag not found'+(S.other&&S.other.length?' (sees tag '+S.other.join(', ')+')':'');
rows.forEach((r,i)=>{const c=r.cells,ok=S.found;c[1].textContent=ok?f(S.now[i],i!=2):'-';c[2].textContent=ok?f(S.avg[i],i!=2):'-';
c[3].textContent=ok?'±'+S.jit[i].toFixed(2):'-';let d=ok&&Z?S.avg[i]-Z[i]:null;if(d!==null&&i==3)d=((d+540)%360)-180;c[4].textContent=d===null?'-':f(d,1)});
if(S.fps)$('i').textContent=S.fps+' fps, tag seen in '+S.seen.toFixed(0)+'% of frames'+(S.found?', quality '+S.q.toFixed(0)+', tilt '+f(S.tilt[0],1)+' / '+f(S.tilt[1],1)+' deg':'')+', tag size '+S.tag_mm+' mm, '+S.det;
if(S.found)$('o').textContent='Tag centre as the camera sees it: '+f(S.right,1)+' cm right, '+f(S.up,1)+' cm up, '+S.dist.toFixed(1)+' cm away. Steadier than x/y, but it also moves when the camera tilts.';
if(S.fps)$('cs').textContent=S.calibrated?'Calibrated (calib.json).':'NOT calibrated: distances use a guessed lens angle and will be off.'},150)
</script></body></html>"""


def serve(cam, port, tag_size_m=0.160, target_id=0):
    tr = Tracker(cam, tag_size_m, target_id)

    class H(http.server.BaseHTTPRequestHandler):
        def log_message(self, *a):
            pass

        def _send(self, ctype, body):
            self.send_response(200)
            self.send_header("Content-Type", ctype)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)

        def do_POST(self):
            path, _, q = self.path.partition("?cm=")
            if path != "/calibrate":
                return self.send_error(404)
            try:
                msg = tr.calibrate(float(q))
            except ValueError:
                msg = "Enter the distance in cm."
            self._send("text/plain; charset=utf-8", msg.encode())

        def do_GET(self):
            if self.path == "/":
                self._send("text/html; charset=utf-8", PAGE.encode())
            elif self.path == "/state":
                stale = not tr.hist or time.time() - tr.hist[-1][0] > 1.0
                self._send("application/json", json.dumps({"fps": 0} if stale else tr.state).encode())
            elif self.path == "/stream":
                self.send_response(200)
                self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=f")
                self.end_headers()
                n = 0
                try:
                    while cam.running:
                        with tr.cond:
                            if not tr.cond.wait_for(lambda: tr.n != n, 1.0):
                                continue
                            n, j = tr.n, tr.jpeg
                        self.wfile.write(b"--f\r\nContent-Type: image/jpeg\r\nContent-Length: %d\r\n\r\n" % len(j) + j + b"\r\n")
                except OSError:
                    pass
            else:
                self.send_error(404)

    srv = socketserver.ThreadingTCPServer(("127.0.0.1", port), H)
    srv.daemon_threads = True
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    return tr
