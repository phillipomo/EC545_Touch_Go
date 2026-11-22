# flight_con/bench_imu.py - verify the IMU and attitude filter. No motors are used.
#
#   mpremote exec "import bench_imu; bench_imu.wizard()"   # find axis mapping -> config lines
#   mpremote exec "import bench_imu; bench_imu.live()"     # watch roll/pitch/yaw live
#
# Pass conditions for live(): flat -> roll/pitch ~0; right side down -> roll +;
# nose down -> pitch +; turn clockwise (seen from above) -> yaw increases.
import time

from machine import I2C, Pin

import config as C
from attitude import Attitude
from imu import ACC_LSB, GYR_LSB, IMU

_AX = "xyz"


def _make_imu():
    i2c = I2C(C.I2C_ID, scl=Pin(C.I2C_SCL), sda=Pin(C.I2C_SDA), freq=C.I2C_FREQ)
    imu = IMU(i2c)
    print("IMU found. Calibrating gyro - keep the drone still...")
    imu.calibrate()
    print("gyro bias (dps):", [round(b / GYR_LSB, 2) for b in imu.gbias])
    return imu


def _countdown(msg, secs=3):
    print("\n>>> " + msg)
    for s in range(secs, 0, -1):
        print("    starting in", s)
        time.sleep(1)
    print("    GO")


def _record(imu, secs=4.0):
    """Integrate gyro (deg) over the window; average accel (g) over the last second."""
    integ = [0.0, 0.0, 0.0]
    acc = [0.0, 0.0, 0.0]
    n_acc = 0
    t0 = time.ticks_us()
    prev = t0
    while True:
        now = time.ticks_us()
        el = time.ticks_diff(now, t0) / 1e6
        if el >= secs:
            break
        dt = time.ticks_diff(now, prev) / 1e6
        prev = now
        v = imu.read_raw()
        for k in range(3):
            integ[k] += (v[3 + k] - imu.gbias[k]) / GYR_LSB * dt
            if el > secs - 1.0:
                acc[k] += v[k] / ACC_LSB
        if el > secs - 1.0:
            n_acc += 1
        time.sleep_ms(3)
    return integ, [a / max(1, n_acc) for a in acc]


def _argmax_abs(vals, exclude=()):
    best = None
    for i, v in enumerate(vals):
        if i in exclude:
            continue
        if best is None or abs(v) > abs(vals[best]):
            best = i
    return best


def _sign(v):
    return 1 if v >= 0 else -1


def wizard():
    imu = _make_imu()
    _countdown("STEP 1/4: leave the drone FLAT and still", 2)
    _, level = _record(imu, 2.0)
    up = _argmax_abs(level)
    print("    gravity on", _AX[up], "=", round(level[up], 3), "g")

    _countdown("STEP 2/4: slowly tilt NOSE DOWN about 30 deg and HOLD it there")
    g_nose, a_nose = _record(imu)
    _countdown("    back to FLAT", 2)
    _countdown("STEP 3/4: slowly tilt RIGHT SIDE DOWN about 30 deg and HOLD it there")
    g_right, a_right = _record(imu)
    _countdown("    back to FLAT", 2)
    _countdown("STEP 4/4: flat on the table, ROTATE CLOCKWISE (seen from above) ~90 deg")
    g_cw, _ = _record(imu)

    fwd = _argmax_abs([a_nose[k] - level[k] for k in range(3)], exclude=(up,))
    right = _argmax_abs([a_right[k] - level[k] for k in range(3)], exclude=(up, fwd))
    gp = _argmax_abs(g_nose)
    gr = _argmax_abs(g_right)
    gy = _argmax_abs(g_cw)
    ok = all(abs(x) > 10 for x in (g_nose[gp], g_right[gr], g_cw[gy])) and len({gp, gr, gy}) == 3

    # nose down: the 'up' vector leans backward -> forward axis reads negative
    acc_f = (fwd, -_sign(a_nose[fwd] - level[fwd]))
    acc_r = (right, -_sign(a_right[right] - level[right]))
    acc_u = (up, _sign(level[up]))
    print("\nmeasured rotations (deg): nose-down", [round(x) for x in g_nose],
          "right-down", [round(x) for x in g_right], "clockwise", [round(x) for x in g_cw])
    if not ok:
        print("!! motion not clear (each step needs >10 deg on a distinct axis). Run again.")
        return
    print("\nPaste these into flight_con/config.py:\n")
    print("ACC_F = (%d, %+d)" % acc_f)
    print("ACC_R = (%d, %+d)" % acc_r)
    print("ACC_U = (%d, %+d)" % acc_u)
    print("GYR_ROLL = (%d, %+d)" % (gr, _sign(g_right[gr])))
    print("GYR_PITCH = (%d, %+d)" % (gp, _sign(g_nose[gp])))
    print("GYR_YAW = (%d, %+d)" % (gy, _sign(g_cw[gy])))


def live(secs=60):
    imu = _make_imu()
    att = Attitude(C.COMP_ALPHA)
    att.level(imu.read()[0])
    print("live attitude for %d s (roll + right down, pitch + nose down, yaw + clockwise)" % secs)
    t0 = time.ticks_ms()
    prev = time.ticks_us()
    n = 0
    while time.ticks_diff(time.ticks_ms(), t0) < secs * 1000:
        now = time.ticks_us()
        dt = time.ticks_diff(now, prev) / 1e6
        prev = now
        acc, gyr = imu.read()
        att.update(acc, gyr, dt)
        n += 1
        if n % 50 == 0:
            print("roll %+6.1f  pitch %+6.1f  yaw %+7.1f | rates %+6.1f %+6.1f %+6.1f dps"
                  % (att.roll, att.pitch, att.yaw, gyr[0], gyr[1], gyr[2]))
        time.sleep_ms(3)
