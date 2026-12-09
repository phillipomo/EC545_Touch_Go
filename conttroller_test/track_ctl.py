"""
Pad-tracking position controller for flight_con (mocap only).

Why a new controller (2026-12-09, from the real logs):
  * the drone answers a tilt command only after ~0.25-0.30 s (BLE + firmware angle loop
    ANGLE_KP 6 => ~0.17 s) plus a ~0.1 s lag; the old HoldController ran PD on a velocity that
    is itself ~0.1 s late (MocapSubscriber's 0.1 s smoothing) => ~15 deg phase margin =>
    the +/-8 cm, 2-3 s wander seen over the pad (track_20261209-000546.csv);
  * mocap frames reach the laptop at ~31 Hz with +/-15 ms arrival jitter (~4 mm effective
    position noise), so raw differencing for velocity is noisy;
  * a lean bias of ~1 deg per axis (payload / trim) that the old integrator soaked up over
    ~4 s => the drift after take-off.

What it does (horizontal; height + heading are the same loops as HoldController):
  1. Kalman filter per room axis, state [position, velocity, disturbance-acceleration], fed
     with the acceleration our own commands should produce (delay + lag model) -> low-lag
     velocity and a disturbance estimate that converges in ~1 s (the lean bias / drift).
  2. Predictor: runs that model forward over the command delay using the commands already
     on their way, so the PID acts on where the drone WILL be when this command lands.
  3. PID + disturbance cancellation + target velocity / acceleration feed-forward, converted
     to tilt with the identified tilt gain, sticks dithered (0.2 deg steps).
  4. The disturbance estimate (in the drone's body frame) is saved as lean_trim.json and
     loaded at the next take-off, so the first seconds don't drift.
Gains tuned in conttroller_test/sim/pad_sim.py (plant fitted to the 2026-12-08/09 logs).
"""
import bisect
import json
import math
from pathlib import Path

import mocap_hold as mh
from mocap_hold import body_to_world, clamp, world_to_body, wrap180

G = 9.81
LEAN_TRIM_FILE = Path(__file__).with_name("lean_trim.json")

# ---- controller's internal plant model. Fitted to the LIGHT drone (camera removed) it is
# ~0.30-0.40 s delay, tilt gain ~1.55; these are the values the ROBUST tune picked for the
# predictor (a model gain a bit under the true one = slightly softer, more margin).
MODEL_DELAY = 0.394     # s, command set -> attitude starts to move (BLE + firmware angle loop)
MODEL_TAU = 0.092       # s, first-order attitude lag after that
MODEL_GAIN = 1.39       # achieved tilt / commanded tilt

# ---- gains: sim/pad_sim.py --tune, light drone (robust over 10 plant variants delay 0.28-0.42 s /
# gain 1.3-1.8, + 5 edge plants, + a take-off kick; 2026-12-09). Re-tune if the weight changes.
KP = 3.99               # m/s^2 per m of (predicted) position error
KD = 2.49               # m/s^2 per m/s of velocity error
KI = 0.803              # m/s^2 per m*s
I_MAX = 0.4             # m/s^2 integrator clamp
K_DIST = 0.167          # fraction of the estimated disturbance cancelled directly
PRED_H = 0.365          # s the predictor looks ahead
MAX_TILT = 6.0          # deg
# Kalman filter noise (continuous-time spectral densities / measurement sd)
Q_ACC = 2.72            # (m/s^2)^2 / Hz  unmodelled acceleration
Q_DIST = 0.30           # (m/s^2)^2 / s   disturbance random walk (how fast the lean estimate moves)
R_POS = 0.0108          # m  effective position noise (incl. 31 Hz arrival-time jitter)
D_MAX = 0.6             # m/s^2 clamp on the disturbance estimate (~3.5 deg of lean)
TRIM_SKIP_S = 3.0       # learned lean: ignore the first seconds after engage (estimate converging)


def load_lean_trim():
    """Body-frame disturbance (fwd, right) in m/s^2 learned on the last flight, or (0, 0)."""
    try:
        d = json.loads(LEAN_TRIM_FILE.read_text())
        return (clamp(float(d["fwd"]), -D_MAX, D_MAX), clamp(float(d["right"]), -D_MAX, D_MAX))
    except (OSError, ValueError, KeyError, TypeError):
        return (0.0, 0.0)


def save_lean_trim(fwd, right):
    LEAN_TRIM_FILE.write_text(json.dumps({
        "fwd": round(fwd, 4), "right": round(right, 4),
        "fwd_deg": round(math.degrees(math.atan(fwd / G)), 2),
        "right_deg": round(math.degrees(math.atan(right / G)), 2)}) + "\n")


class AxisKF:
    """1-D Kalman filter, state [p, v, d]: p'' = u + d, u = modelled command acceleration,
    d = disturbance (random walk). Measurements are positions that are `lag` seconds old."""

    def __init__(self, q_acc=Q_ACC, q_dist=Q_DIST, r=R_POS):
        self.q_acc, self.q_dist, self.r2 = q_acc, q_dist, r * r
        self.reset(0.0)

    def reset(self, p, v=0.0, d=0.0, var_d=0.05):
        self.x = [p, v, d]
        self.P = [[1e-4, 0.0, 0.0], [0.0, 0.04, 0.0], [0.0, 0.0, var_d]]

    def predict(self, dt, u):
        if dt <= 0:
            return
        p, v, d = self.x
        a = u + d
        self.x = [p + v * dt + 0.5 * a * dt * dt, v + a * dt, d]
        F = ((1.0, dt, 0.5 * dt * dt), (0.0, 1.0, dt), (0.0, 0.0, 1.0))
        P = self.P
        FP = [[sum(F[i][k] * P[k][j] for k in range(3)) for j in range(3)] for i in range(3)]
        Pn = [[sum(FP[i][k] * F[j][k] for k in range(3)) for j in range(3)] for i in range(3)]
        q = self.q_acc
        Pn[0][0] += q * dt ** 3 / 3
        Pn[0][1] += q * dt ** 2 / 2
        Pn[1][0] += q * dt ** 2 / 2
        Pn[1][1] += q * dt
        Pn[2][2] += self.q_dist * dt
        self.P = Pn

    def update(self, z, lag=0.0):
        H = (1.0, -lag, 0.0)
        P = self.P
        PH = [sum(P[i][k] * H[k] for k in range(3)) for i in range(3)]
        S = sum(H[i] * PH[i] for i in range(3)) + self.r2
        K = [PH[i] / S for i in range(3)]
        y = z - (self.x[0] - lag * self.x[1])
        self.x = [self.x[i] + K[i] * y for i in range(3)]
        self.P = [[P[i][j] - K[i] * PH[j] for j in range(3)] for i in range(3)]
        self.x[2] = clamp(self.x[2], -D_MAX, D_MAX)
        return y


class TrackController(mh.HoldController):
    """Drop-in for mocap_hold.HoldController (same target / target_vel / hover / i_h,
    same height and heading loops), with the horizontal loop replaced. Call update() with
    now= (time.monotonic()) and age= (mocap age of pos) every loop."""

    def __init__(self, kp=KP, kd=KD, ki=KI, k_dist=K_DIST, pred_h=PRED_H, max_tilt=MAX_TILT,
                 q_acc=Q_ACC, q_dist=Q_DIST, r_pos=R_POS, delay=MODEL_DELAY, tau=MODEL_TAU,
                 gain=MODEL_GAIN, trim=None, scale=1.0):
        # scale < 1 softens the PID (field knob: track_pad.py --gain-scale) if the drone shakes
        self.kp, self.kd, self.ki, self.k_dist = kp * scale, kd * scale, ki * scale, k_dist
        self.pred_h, self.max_tilt = pred_h, max_tilt
        self.delay, self.tau, self.gain = delay, tau, gain
        self.kq = (q_acc, q_dist, r_pos)
        self.trim = trim if trim is not None else load_lean_trim()
        self.target_acc = [0.0, 0.0, 0.0]

    # ---- life cycle
    def engage(self, pos, heading, thr, now=0.0, vel=None):
        super().engage(pos, heading, thr)
        self.target_acc = [0.0, 0.0, 0.0]
        dx, dz = body_to_world(self.trim[0], self.trim[1], heading)
        v = vel or (0.0, 0.0, 0.0)
        self.kf = [AxisKF(*self.kq), AxisKF(*self.kq)]
        self.kf[0].reset(pos[0], v[0], dx)
        self.kf[1].reset(pos[2], v[2], dz)
        self.ht, self.ha = [], []        # commands sent: times, (world ax, world az) accel
        self.af = [0.0, 0.0]             # modelled (lagged) acceleration now
        self.t_last = now
        self.last_frame = None
        self.i_xy = [0.0, 0.0]
        self.resid_xy = [0.0, 0.0]       # stick dithering remainders (roll, pitch)
        self.d_body_sum = [0.0, 0.0]
        self.d_body_n = 0
        self.t_engage = now

    # ---- command model
    def _cmd_at(self, t):
        """World accel command in effect at firmware time t (sent at t - delay)."""
        i = bisect.bisect_right(self.ht, t - self.delay) - 1
        return self.ha[i] if i >= 0 else (0.0, 0.0)

    def _advance_model(self, t0, t1, af):
        """Step the lagged acceleration from t0 to t1 using sent commands. Returns new af."""
        af = list(af)
        t = t0
        while t < t1 - 1e-9:
            h = min(0.01, t1 - t)
            c = self._cmd_at(t + h)
            k = 1.0 - math.exp(-h / self.tau)
            af[0] += (c[0] - af[0]) * k
            af[1] += (c[1] - af[1]) * k
            t += h
        return af

    def coast(self, now, heading):
        """Mocap gap: the caller sends level sticks; keep the model in step."""
        self._record(now, 0.0, 0.0, heading)
        self._step_estimate(now)

    def _record(self, now, pitch_deg, roll_deg, heading):
        af = self.gain * G * math.tan(math.radians(pitch_deg))
        ar = self.gain * G * math.tan(math.radians(roll_deg))
        ax, az = body_to_world(af, ar, heading)
        self.ht.append(now)
        self.ha.append((ax, az))
        if len(self.ht) > 400:                             # keep ~the last few seconds
            del self.ht[:200]
            del self.ha[:200]

    def _step_estimate(self, now):
        dt = now - self.t_last
        if dt <= 0:
            return
        # predict with the mean modelled acceleration over the step
        af0 = self.af
        self.af = self._advance_model(self.t_last, now, af0)
        for i in range(2):
            self.kf[i].predict(dt, 0.5 * (af0[i] + self.af[i]))
        self.t_last = now

    # ---- main step
    def update(self, pos, vel, heading, dt, max_thr=100, now=None, age=0.0, **_):
        if now is None:
            now = self.t_last + dt
        self._step_estimate(now)
        frame = (pos[0], pos[2])
        if frame != self.last_frame:                       # a new mocap frame
            self.last_frame = frame
            self.kf[0].update(pos[0], age)
            self.kf[1].update(pos[2], age)

        # ---- predict ahead over the command delay
        H = self.pred_h
        p = [self.kf[0].x[0], self.kf[1].x[0]]
        v = [self.kf[0].x[1], self.kf[1].x[1]]
        d = [self.kf[0].x[2], self.kf[1].x[2]]
        af = list(self.af)
        t = now
        while t < now + H - 1e-9:
            h = min(0.02, now + H - t)
            af_n = self._advance_model(t, t + h, af)
            for i in range(2):
                a = 0.5 * (af[i] + af_n[i]) + d[i]
                p[i] += v[i] * h + 0.5 * a * h * h
                v[i] += a * h
            af = af_n
            t += h

        tv, ta = self.target_vel, self.target_acc
        tp = (self.target[0] + tv[0] * H, self.target[2] + tv[2] * H)
        e = (tp[0] - p[0], tp[1] - p[1])
        ev = (tv[0] - v[0], tv[2] - v[1])
        a_cmd = [0.0, 0.0]
        for i in range(2):
            self.i_xy[i] = clamp(self.i_xy[i] + self.ki * e[i] * dt, -I_MAX, I_MAX)
            a_cmd[i] = (self.kp * e[i] + self.kd * ev[i] + self.i_xy[i]
                        + ta[2 * i] - self.k_dist * d[i])
        a_f, a_r = world_to_body(a_cmd[0], a_cmd[1], heading)
        pitch_deg = clamp(math.degrees(math.atan(a_f / (self.gain * G))), -self.max_tilt, self.max_tilt)
        roll_deg = clamp(math.degrees(math.atan(a_r / (self.gain * G))), -self.max_tilt, self.max_tilt)
        # anti-windup: undo the integration step while the tilt is saturated
        if abs(pitch_deg) >= self.max_tilt or abs(roll_deg) >= self.max_tilt:
            for i in range(2):
                self.i_xy[i] = clamp(self.i_xy[i] - self.ki * e[i] * dt, -I_MAX, I_MAX)

        # sticks: 1 unit = 0.2 deg; dither the rounding remainder like the throttle
        r_s = roll_deg * 5 + self.resid_xy[0]
        p_s = pitch_deg * 5 + self.resid_xy[1]
        r_i, p_i = round(r_s), round(p_s)
        self.resid_xy = [clamp(r_s - r_i, -1, 1), clamp(p_s - p_i, -1, 1)]
        self._record(now, p_i / 5.0, r_i / 5.0, heading)

        # learned lean (body frame) for next time: averaged once the estimate has converged
        db = world_to_body(d[0], d[1], heading)
        if now - self.t_engage > TRIM_SKIP_S:
            self.d_body_sum[0] += db[0]
            self.d_body_sum[1] += db[1]
            self.d_body_n += 1

        # ---- height and heading: unchanged HoldController loops
        (_, _, yaw, thr_int), dbg = super().update(pos, vel, heading, dt, max_thr)
        e_f, e_r = world_to_body(self.target[0] - pos[0], self.target[2] - pos[2], heading)
        dbg.update({"e_fwd": e_f, "e_right": e_r, "roll_deg": roll_deg, "pitch_deg": pitch_deg,
                    "d_fwd": db[0], "d_right": db[1], "kf_vx": self.kf[0].x[1], "kf_vz": self.kf[1].x[1]})
        return (r_i, p_i, yaw, thr_int), dbg

    def learned_trim(self, min_n=150):
        """Mean body-frame disturbance over the flight (None if too short)."""
        if self.d_body_n < min_n:
            return None
        return (self.d_body_sum[0] / self.d_body_n, self.d_body_sum[1] / self.d_body_n)
