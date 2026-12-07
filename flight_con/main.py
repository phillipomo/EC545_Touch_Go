# flight_con/main.py - our flight controller. Replaces the stock main.py when installed.
#
# Never constructs drone.DRONE, so the closed stock controller never touches the motors.
# Loop (LOOP_HZ): buttons/kill -> IMU -> attitude -> safety -> angle P -> rate PID -> mixer
# Telemetry at TELEMETRY_HZ over BLE (laptop droneServer.py shows it, incl. motors).
# Optional (config.TAG_UART): camera AprilTag packets from UART1 forwarded over BLE (tag_nav/).
import time

from machine import ADC, I2C, Pin

import config as C
from attitude import Attitude
from imu import IMU
from motors import Motors
from pid import PID, clamp
from radio import BTN_ARM, BTN_KILL, BTN_LAND, Radio
from safety import DISARMED, STATE_NAMES, Safety


class Battery:
    def __init__(self):
        self.adc = ADC(Pin(C.BAT_ADC_PIN), atten=ADC.ATTN_11DB)
        self.v = self.read_now()

    def read_now(self):
        return self.adc.read_uv() / 1e6 * C.BAT_DIVIDER

    def update(self):                   # low-pass: ignore motor-load spikes
        self.v += 0.05 * (self.read_now() - self.v)
        return self.v


def run():
    motors = Motors()                   # FIRST: all motor pins driven to 0
    led = Pin(C.LED_PIN, Pin.OUT)
    led.value(0)
    i2c = I2C(C.I2C_ID, scl=Pin(C.I2C_SCL), sda=Pin(C.I2C_SDA), freq=C.I2C_FREQ)
    imu = IMU(i2c)
    print("flight_con: calibrating - keep the drone still and level")
    acc0 = imu.calibrate(blink=lambda: led.value(not led.value()))
    att = Attitude(C.COMP_ALPHA)
    if C.LEVEL_AT_BOOT:
        att.level(imu.read()[0])
    led.value(1)                        # solid blue = calibrated (same as stock)
    bat = Battery()
    radio = Radio(C.BLE_NAME)
    safety = Safety()
    tag = None
    if getattr(C, "TAG_UART", False):   # camera board on UART1 (tag_nav/); off by default
        try:
            import tagport
            tag = tagport.TagPort(C.TAG_UART_ID, C.TAG_TX, C.TAG_RX, C.TAG_BAUD)
            print("flight_con: camera UART on, rx", C.TAG_RX, "tx", C.TAG_TX)
        except Exception as e:          # missing tagport.py etc: fly without it
            print("flight_con: camera UART disabled -", e)
    print("flight_con: ready. BENCH =", C.BENCH, "| raw accel at rest", acc0)

    rate_roll = PID(C.RATE_KP, C.RATE_KI, C.RATE_KD, C.RATE_I_LIMIT, C.OUT_LIMIT)
    rate_pitch = PID(C.RATE_KP, C.RATE_KI, C.RATE_KD, C.RATE_I_LIMIT, C.OUT_LIMIT)
    rate_yaw = PID(C.YAW_KP, C.YAW_KI, 0.0, C.RATE_I_LIMIT, C.OUT_LIMIT)
    pids = (rate_roll, rate_pitch, rate_yaw)

    period = 1_000_000 // C.LOOP_HZ
    tel_every = C.LOOP_HZ // C.TELEMETRY_HZ
    t_prev = time.ticks_us()
    t_next = t_prev
    n = 0
    hz, hz_count, hz_t = 0, 0, time.ticks_ms()
    i2c_errors = 0
    thr = 0.0
    clock = 0.0                         # seconds since loop start (ticks wrap; this doesn't)
    last_reason = ""

    try:
        while True:
            now = time.ticks_us()
            dt = time.ticks_diff(now, t_prev) / 1e6
            t_prev = now
            clock += dt

            # 1) buttons first - KILL always wins
            for b in radio.pop_buttons():
                if b == BTN_KILL:
                    safety.kill("KILL button")
                    motors.kill()
                elif b == BTN_LAND:
                    safety.land("LAND button", thr)
                elif b == BTN_ARM:
                    rol_s, pit_s, yaw_s, thr_s = radio.sticks()
                    safety.request_arm(thr_s, att.roll, att.pitch, bat.v,
                                       radio.link_age_s() < C.LINK_TIMEOUT_S)

            # 2) sensors
            try:
                acc, gyr = imu.read()
                i2c_errors = 0
            except OSError:
                i2c_errors += 1
                if i2c_errors >= C.I2C_MAX_ERRORS:
                    safety.kill("IMU read failures")
                    motors.kill()
                continue
            att.update(acc, gyr, dt)
            if n % 10 == 0:
                bat.update()

            # 3) safety + throttle
            rol_s, pit_s, yaw_s, thr_s = radio.sticks()
            stick_thr = max(0, thr_s) / 100.0 * C.THR_LIMIT
            safety.check(att.roll, att.pitch, radio.link_age_s(), bat.v, clock, thr)
            thr = safety.throttle(stick_thr, dt)

            # 4) control
            if safety.state == DISARMED:
                motors.kill()
                for p in pids:
                    p.reset()
            elif thr < C.THR_FLYING:
                motors.idle()           # armed on the ground: spin slowly, no corrections
                for p in pids:
                    p.reset()
            else:
                # angle setpoint = stick + level trim (the tilt that actually holds still)
                sp_roll = clamp(C.ANGLE_KP * (rol_s / 100.0 * C.MAX_ANGLE + C.LEVEL_TRIM_ROLL
                                              - att.roll), -C.MAX_RATE, C.MAX_RATE)
                sp_pitch = clamp(C.ANGLE_KP * (pit_s / 100.0 * C.MAX_ANGLE + C.LEVEL_TRIM_PITCH
                                               - att.pitch), -C.MAX_RATE, C.MAX_RATE)
                sp_yaw = yaw_s / 100.0 * C.MAX_YAW_RATE
                # integrators only once nearly flying: on the floor the drone can't
                # rotate, so they would wind up and kick it sideways at lift-off
                airborne = thr >= C.I_ENABLE_THR
                u_r = rate_roll.update(sp_roll, gyr[0], dt, airborne)
                u_p = rate_pitch.update(sp_pitch, gyr[1], dt, airborne)
                u_y = rate_yaw.update(sp_yaw, gyr[2], dt, airborne)
                # TPA: weaker corrections at high throttle, where each unit of
                # command produces more thrust change
                # battery compensation: same stick -> same lift as the battery sags
                # (thrust ~ (duty x voltage)^2, so scale duty by VBAT_REF / V)
                thr_out = thr * clamp(C.VBAT_REF / max(bat.v, 2.5), C.VBAT_COMP_MIN, C.VBAT_COMP_MAX)
                if thr_out > C.TPA_BREAKPOINT:
                    tpa = 1.0 - C.TPA_RATE * (thr_out - C.TPA_BREAKPOINT) / (1.0 - C.TPA_BREAKPOINT)
                    u_r *= tpa
                    u_p *= tpa
                    u_y *= tpa
                motors.mix(thr_out, u_r, u_p, u_y)

            # 5) camera: forward each new tag packet to the laptop right away, and give the
            #    camera our IMU tilt (more accurate than the tilt it could get from the tag)
            if tag is not None:
                p = tag.poll()
                if p is not None:
                    radio.send_tag(tagport.ble_pack(p))
                if n % C.TAG_ATT_EVERY == 0:
                    tag.send_attitude(att.roll, att.pitch, time.ticks_ms())

            # 6) telemetry + status (slow path)
            n += 1
            hz_count += 1
            if time.ticks_diff(time.ticks_ms(), hz_t) >= 1000:
                hz, hz_count, hz_t = hz_count, 0, time.ticks_ms()
            if n % tel_every == 0:
                o = motors.out
                radio.send((att.roll * 100, att.pitch * 100, att.yaw * 100,
                            rol_s, pit_s, yaw_s, thr_s, bat.v * 100, 0,
                            o[0] * 1000, o[1] * 1000, o[2] * 1000, o[3] * 1000,
                            safety.state, hz,
                            gyr[0] * 10, gyr[1] * 10, gyr[2] * 10))
                if safety.reason != last_reason:
                    print("flight_con:", STATE_NAMES[safety.state], "-", safety.reason)
                    last_reason = safety.reason

            # 7) hold the loop rate
            t_next = time.ticks_add(t_next, period)
            wait = time.ticks_diff(t_next, time.ticks_us())
            if wait > 0:
                time.sleep_us(wait)
            else:
                t_next = time.ticks_us()  # overran: don't try to catch up
    finally:
        motors.kill()                     # Ctrl+C, crash, anything: motors off
        print("flight_con: stopped, motors off")


run()
