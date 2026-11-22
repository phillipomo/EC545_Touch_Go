# flight_con/pid.py - PID with derivative-on-measurement and anti-windup.


def clamp(v, lo, hi):
    return lo if v < lo else hi if v > hi else v


class PID:
    def __init__(self, kp, ki=0.0, kd=0.0, i_limit=1.0, out_limit=1.0):
        self.kp, self.ki, self.kd = kp, ki, kd
        self.i_limit = i_limit
        self.out_limit = out_limit
        self.reset()

    def reset(self):
        self.i = 0.0
        self.prev = None

    def update(self, setpoint, measured, dt, integrate=True):
        err = setpoint - measured
        if integrate:
            self.i = clamp(self.i + self.ki * err * dt, -self.i_limit, self.i_limit)
        # derivative of the measurement (not the error): no kick when the setpoint jumps
        d = 0.0 if self.prev is None or dt <= 0 else -(measured - self.prev) / dt
        self.prev = measured
        return clamp(self.kp * err + self.i + self.kd * d, -self.out_limit, self.out_limit)
