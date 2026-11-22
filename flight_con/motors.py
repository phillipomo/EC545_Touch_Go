# flight_con/motors.py - 4 brushed motors on PWM + X-quad mixer.
#
# Layout and mixer factors live in config.py (MOTOR_NAMES / MOTOR_MIX), measured
# with bench_motors.each():
#        front
#    M4       M1        M1, M3 spin CW
#    M3       M2        M2, M4 spin CCW -> speeding them up yaws the frame CW
from machine import PWM, Pin

import config as C


class Motors:
    def __init__(self):
        # Created first thing at boot so every motor pin is driven to 0 immediately.
        self.pwm = [PWM(Pin(p), freq=C.PWM_FREQ, duty_u16=0) for p in C.MOTOR_PINS]
        self.out = [0.0, 0.0, 0.0, 0.0]     # last commanded fraction 0..1 (for telemetry)

    def kill(self):
        for p in self.pwm:
            p.duty_u16(0)
        self.out = [0.0, 0.0, 0.0, 0.0]

    def set(self, i, frac):
        frac = 0.0 if frac < 0.0 else C.MOTOR_MAX if frac > C.MOTOR_MAX else frac
        self.pwm[i].duty_u16(int(frac * 65535))
        self.out[i] = frac

    def idle(self):
        for i in range(4):
            self.set(i, C.MOTOR_IDLE)

    def mix(self, thr, r, p, y):
        """thr 0..1; r, p, y corrections (fractions). r + = roll right side down,
        p + = nose down, y + = yaw clockwise."""
        y *= C.YAW_MIX_SIGN
        m = [thr + fr * r + fp * p + fy * y for fr, fp, fy in C.MOTOR_MIX]
        # keep the attitude correction when one motor saturates: shift all down
        over = max(m) - C.MOTOR_MAX
        if over > 0:
            m = [v - over for v in m]
        for i in range(4):
            self.set(i, max(C.MOTOR_IDLE, m[i]))
