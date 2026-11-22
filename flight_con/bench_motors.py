# flight_con/bench_motors.py - motor checks.  !!! PROPELLERS OFF !!!
#
#   mpremote exec "import bench_motors; bench_motors.dry()"     # no motors: loop timing only
#   mpremote exec "import bench_motors; bench_motors.each()"    # spin M1..M4 one at a time
#   mpremote exec "import bench_motors; bench_motors.mixer()"   # full control loop, tilt by hand
#
# each():  pass = the motor that spins matches the printed position.
# mixer(): pass = tilting a side DOWN makes that side's motors speed UP
#          (right down -> M1/M2 up; nose down -> M1/M4 up), and the loop runs >= LOOP_HZ.
import gc
import time

from machine import I2C, Pin

import config as C
from attitude import Attitude
from imu import IMU
from motors import Motors
from pid import PID, clamp


def _warn(secs=5):
    print("!!! PROPELLERS MUST BE OFF !!!  Ctrl+C stops everything.")
    for s in range(secs, 0, -1):
        print("    motors start in", s)
        time.sleep(1)


def each(duty=0.12, on_s=1.5):
    m = Motors()
    try:
        _warn()
        for i, name in enumerate(C.MOTOR_NAMES):
            print("spinning", name, "(GPIO %d)" % C.MOTOR_PINS[i])
            m.set(i, duty)
            time.sleep(on_s)
            m.kill()
            time.sleep(1.0)
        print("done. Did each motor match its position?")
    finally:
        m.kill()


class _DryMotors(Motors):
    """Same mixer math, no PWM output."""
    def __init__(self):
        self.out = [0.0, 0.0, 0.0, 0.0]

    def set(self, i, frac):
        self.out[i] = max(0.0, min(C.MOTOR_MAX, frac))

    def kill(self):
        self.out = [0.0, 0.0, 0.0, 0.0]


def _control_loop(m, base, secs, show):
    i2c = I2C(C.I2C_ID, scl=Pin(C.I2C_SCL), sda=Pin(C.I2C_SDA), freq=C.I2C_FREQ)
    imu = IMU(i2c)
    print("calibrating - keep still")
    imu.calibrate()
    att = Attitude(C.COMP_ALPHA)
    att.level(imu.read()[0])
    pr = PID(C.RATE_KP, C.RATE_KI, C.RATE_KD, C.RATE_I_LIMIT, C.OUT_LIMIT)
    pp = PID(C.RATE_KP, C.RATE_KI, C.RATE_KD, C.RATE_I_LIMIT, C.OUT_LIMIT)
    py = PID(C.YAW_KP, C.YAW_KI, 0.0, C.RATE_I_LIMIT, C.OUT_LIMIT)
    period = 1_000_000 // C.LOOP_HZ
    gc.collect()
    t0 = time.ticks_ms()
    prev = time.ticks_us()
    t_next = prev
    n, worst_us, overruns = 0, 0, 0
    while time.ticks_diff(time.ticks_ms(), t0) < secs * 1000:
        start = time.ticks_us()
        dt = time.ticks_diff(start, prev) / 1e6
        prev = start
        acc, gyr = imu.read()
        att.update(acc, gyr, dt)
        u_r = pr.update(clamp(-C.ANGLE_KP * att.roll, -C.MAX_RATE, C.MAX_RATE), gyr[0], dt)
        u_p = pp.update(clamp(-C.ANGLE_KP * att.pitch, -C.MAX_RATE, C.MAX_RATE), gyr[1], dt)
        u_y = py.update(0.0, gyr[2], dt)
        m.mix(base, u_r, u_p, u_y)
        work = time.ticks_diff(time.ticks_us(), start)
        worst_us = max(worst_us, work)
        n += 1
        if show and n % (C.LOOP_HZ // 5) == 0:
            print("roll %+5.1f pitch %+5.1f | M1 %3d  M2 %3d  M3 %3d  M4 %3d (permille)"
                  % ((att.roll, att.pitch) + tuple(int(o * 1000) for o in m.out)))
        t_next = time.ticks_add(t_next, period)
        wait = time.ticks_diff(t_next, time.ticks_us())
        if wait > 0:
            time.sleep_us(wait)
        else:
            overruns += 1
            t_next = time.ticks_us()
    el = time.ticks_diff(time.ticks_ms(), t0) / 1000
    print("\nloop: %.0f Hz achieved (target %d), worst iteration %.2f ms, overruns %d"
          % (n / el, C.LOOP_HZ, worst_us / 1000, overruns))


def dry(secs=5):
    print("dry run: control loop with NO motor output (timing check)")
    _control_loop(_DryMotors(), 0.3, secs, show=False)


def mixer(base=0.25, secs=20):
    m = Motors()
    try:
        _warn()
        print("tilt the drone by hand: the side you push DOWN should speed UP")
        _control_loop(m, base, secs, show=True)
    finally:
        m.kill()
        print("motors off")
