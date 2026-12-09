# flight_con/config.py - every pin, address, gain and limit in one place.
#
# Conventions used everywhere in flight_con (body frame):
#   roll  + = right side down        pitch + = nose down (= forward)
#   yaw   + = clockwise seen from above
#   sticks: -100..100, same 8-byte packet as the stock controller

# ---------------------------------------------------------------- safety
BENCH = False            # True: main.py runs everything but NEVER arms the motors.
                        # Set False only after bench_imu.py and bench_motors.py pass.
BLE_NAME = "pyDrone"    # same name, so the laptop scripts find it

# ---------------------------------------------------------------- pins
# Source: 01Studio micropython ports/esp32/boards/PYDRONE_V1.1/mpconfigboard.h
MOTOR_PINS = (4, 5, 40, 41)     # M1..M4
# Positions MEASURED with bench_motors.each() (the wiki's layout was off by one corner),
# using the same "front" (nose) as the IMU wizard:
#        front
#    M4       M1        M1, M3 spin CW  (diagonal pair; M1 measured CW from above)
#    M3       M2        M2, M4 spin CCW
MOTOR_NAMES = ("M1 front-right", "M2 rear-right", "M3 rear-left", "M4 front-left")
# Mixer: per motor (roll, pitch, yaw) factors.
#   roll  +1 = left-side motor  (more thrust on the left rolls the right side down)
#   pitch +1 = rear motor       (more thrust at the rear pitches the nose down)
#   yaw   +1 = CCW-spinning prop (speeding CCW props yaws the frame clockwise)
MOTOR_MIX = ((-1, -1, -1),      # M1 front-right, CW
             (-1, +1, +1),      # M2 rear-right,  CCW
             (+1, +1, -1),      # M3 rear-left,   CW
             (+1, -1, +1))      # M4 front-left,  CCW
I2C_ID = 1                      # sensors only answer on hardware bus 1 (bus 0 sees nothing)
I2C_SCL = 15
I2C_SDA = 16
I2C_FREQ = 400_000
LED_PIN = 46                    # blue LED
BAT_ADC_PIN = 2
BAT_DIVIDER = 5.02              # 40.2k / 10k divider (wiki: VBAT = ADC * 5.02)

IMU_ADDR = 0x6A                 # QMI8658A (WHO_AM_I = 0x05)  - confirmed by bus scan
BARO_ADDR = 0x76                # SPA06-003                   - confirmed by bus scan
MAG_ADDR = 0x2C                 # QMC5883P                    - confirmed by bus scan

# ---------------------------------------------------------------- IMU axis mapping
# (sensor axis index 0=x 1=y 2=z, sign). Defaults are a guess for a z-up,
# x-forward chip. Run bench_imu.py: its wizard prints the correct lines.
ACC_F = (1, -1)                 # body forward
ACC_R = (0, -1)                 # body right
ACC_U = (2, +1)                 # body up (reads +1 g when flat)  - z confirmed
GYR_ROLL = (1, -1)              # + = right side going down
GYR_PITCH = (0, +1)             # + = nose going down
GYR_YAW = (2, -1)               # + = turning clockwise from above

# ---------------------------------------------------------------- loop
LOOP_HZ = 250                   # IMU read is ~0.74 ms, so 250 Hz (4 ms) leaves headroom
TELEMETRY_HZ = 20
COMP_ALPHA = 0.998              # complementary filter: gyro weight (time const ~2 s @250 Hz).
# Was 0.99 (~0.4 s). In flight the accelerometer reads thrust+drag, not gravity, so it sees
# "level" while the drone accelerates; with a 0.4 s trust the estimate leaned into every
# acceleration and the angle loop tilted further = take-off runaways / slow sway
# (track_20261209-010448: firmware read 4 deg nose-down while accelerating backward 1.5 m/s^2).
LEVEL_AT_BOOT = True            # treat the boot surface as level (like the stock firmware)

# ---------------------------------------------------------------- motors
PWM_FREQ = 15_000               # brushed coreless motors via MOSFET: 10-20 kHz typical
MOTOR_IDLE = 0.06               # spin when armed with throttle at zero
MOTOR_MAX = 1.0
THR_LIMIT = 1.0                 # stick 100 = 100 % motor power (was 0.85; with the camera payload lift-off ~ stick 80, 2026-12-08 logs)
YAW_MIX_SIGN = +1               # flip to -1 if yaw corrections turn the wrong way

# ---------------------------------------------------------------- control
# Cascaded: angle error -> rate setpoint (P) -> rate PID on gyro -> mixer.
# Starting points for a ~50 g brushed quad. They WILL need tuning.
MAX_ANGLE = 20.0                # deg of tilt at full stick
# Level trim: the tilt that actually holds the drone still, added to every angle
# setpoint. Measured from two manual flights (fc_20261122-121721 / -122148): to stay
# in place the drone averaged roll +1.0 / +0.94 deg; pitch -0.4 / -0.1 (noise -> 0).
LEVEL_TRIM_ROLL = 1.0           # deg, + = right side down
LEVEL_TRIM_PITCH = 0.0          # deg, + = nose down
MAX_YAW_RATE = 120.0            # deg/s at full yaw stick
MAX_RATE = 200.0                # deg/s limit on the angle loop output
ANGLE_KP = 6.0                  # deg/s per deg of angle error
RATE_KP = 0.0025                # throttle fraction per deg/s of rate error
RATE_KI = 0.003
RATE_KD = 0.00005
YAW_KP = 0.004
YAW_KI = 0.002
RATE_I_LIMIT = 0.15             # integrator clamp (fraction of throttle)
OUT_LIMIT = 0.30                # max correction per axis (fraction of throttle)
THR_FLYING = 0.15               # below this throttle: motors idle, no corrections
I_ENABLE_THR = 0.45             # below this the PID integrators are frozen (hover ~0.64-0.68):
                                # stops "ground windup" while sitting on the floor (hold_20261122-135928)
# Battery compensation: motor power = throttle x VBAT_REF / battery voltage, so the
# same stick gives the same lift all flight. VBAT_REF = typical voltage under load
# mid-flight, so the hover stick stays ~75. Factor clamped to [MIN, MAX].
VBAT_REF = 3.45
VBAT_COMP_MIN = 0.90
VBAT_COMP_MAX = 1.15
# TPA (throttle PID attenuation): motors respond harder at high throttle, so scale the
# corrections down above TPA_BREAKPOINT, reaching (1 - TPA_RATE) at full throttle.
TPA_BREAKPOINT = 0.50
TPA_RATE = 0.40

# IMU on-chip low-pass filter (QMI8658A CTRL5). 0x55 = accel + gyro LPF on, mode 2
# (5.39 % of the ~900 Hz ODR, about 50 Hz): blocks prop vibration, keeps real motion.
# Previous value 0x77 = mode 3 (~120-134 Hz).
IMU_CTRL5 = 0x55

# ---------------------------------------------------------------- failsafes
MAX_TILT_KILL = 60.0            # deg: beyond this, motors cut immediately
ARM_MAX_TILT = 20.0             # deg: refuse to arm if tilted more than this
LINK_TIMEOUT_S = 0.5            # no packet for this long -> auto-land
LAND_RAMP_PER_S = 0.25          # auto-land: throttle fraction removed per second
BAT_LOW_V = 3.2
BAT_LOW_S = 2.0                 # must stay low this long (ignores sag spikes)
I2C_MAX_ERRORS = 5              # consecutive IMU read failures -> motors cut

# ---------------------------------------------------------------- camera board (tag_nav/)
# AprilTag pose from the ESP32-S3 CAM board over UART1, forwarded to the laptop over BLE.
# Needs tagport.py on the drone (mpremote fs cp ../tag_nav/drone/tagport.py :tagport.py).
TAG_UART = True                # off: main.py never touches the UART
TAG_UART_ID = 1
TAG_TX = 17                     # drone TX -> CAM GPIO41 (RX)
TAG_RX = 18                     # drone RX <- CAM GPIO14 (TX)
TAG_BAUD = 115200
TAG_ATT_EVERY = 2                # send roll/pitch to the camera every Nth loop (2 = 125 Hz)
