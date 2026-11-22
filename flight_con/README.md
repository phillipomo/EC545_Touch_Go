# flight_con: custom flight controller for the pyDrone

This MicroPython code runs on the drone itself. It replaces 01Studio's closed `drone` module: it never creates `drone.DRONE`, so you control the motors directly. It speaks the same Bluetooth packet format as the laptop scripts in `../conttroller_test/`.

| File | Role |
|---|---|
| `config.py` | All pins, addresses, gains, limits, and the `BENCH` safety switch |
| `imu.py` | QMI8658A driver (I2C bus 1, address 0x6A): reads accel/gyro and calibrates the gyro bias |
| `attitude.py` | Complementary filter that produces roll / pitch / yaw |
| `pid.py` | PID controller (derivative on measurement, anti-windup) |
| `motors.py` | Drives the 4 motors with PWM (GPIO 4/5/40/41) and mixes the controller outputs. Positions: M1 front-right, M2 rear-right, M3 rear-left, M4 front-left (measured) |
| `safety.py` | Arm/disarm/land state machine and failsafes |
| `radio.py` | Bluetooth link: receives sticks and buttons, sends telemetry |
| `main.py` | 250 Hz control loop |
| `bench_imu.py` / `bench_motors.py` | Bring-up tests |
| `drone_mocap_viewer.py` | **Laptop-side** (not uploaded): mocap MQTT subscriber used by the hover and tracking scripts, and a standalone pose viewer |
| `stock/` | 01Studio's original `main.py` and Bluetooth helpers, for reverting |

The sections after the bring-up checklist explain [how the files work together](#system-overview) for the mocap hover and landing-pad tracking, with block and state diagrams.

Conventions: roll + means the right side goes down, pitch + means the nose goes down (forward), and yaw + means clockwise seen from above.

Buttons:
- **Y (24) = ARM.** Only accepted with throttle at 0, the drone level, battery OK, and `BENCH = False`.
- **A (72) = LAND.** Ramps the throttle down.
- **X (136) = KILL.** Cuts the motors immediately.

The throttle stick is **absolute** here: stick ≤ 0 means 0 %, and 1..100 means 1..100 % × `THR_LIMIT`.

## Commands
In these commands, `M` stands for `../.venv/bin/mpremote connect /dev/cu.usbmodem1301`. The port name can change; check it with `ls /dev/cu.usbmodem*`.

```
# upload the library and bench files (does NOT replace the stock main.py)
M fs cp config.py imu.py attitude.py pid.py motors.py safety.py radio.py bench_imu.py bench_motors.py :
M reset          # when finished: restart the drone into whatever main.py it has
```

## Bring-up checklist (do these in order)
1. **Done:** I2C scan found the IMU 0x6A, barometer 0x76, and compass 0x2C on bus 1. The IMU ID checks out, and the loop runs at 250 Hz.
2. **IMU axes:** run `M exec "import bench_imu; bench_imu.wizard()"`.
   - Follow the timed prompts: flat, nose down, right side down, rotate clockwise.
   - Paste the printed `ACC_*` / `GYR_*` lines into `config.py`, then upload `config.py` again.
3. **Attitude check:** run `M exec "import bench_imu; bench_imu.live()"`.
   - Tilt the drone by hand. Each sign should match the conventions above.
4. **PROPS OFF, motor order:** run `M exec "import bench_motors; bench_motors.each()"`.
   - Each motor should spin at the printed position.
5. **PROPS OFF, mixer:** run `M exec "import bench_motors; bench_motors.mixer()"`.
   - The side you push down should speed up. For example, right side down should raise M1/M2 and nose down should raise M1/M4.
6. **Install as the boot program:** `M fs cp main.py :main.py`, then `M reset`.
   - With `BENCH = True` it boots, sends telemetry, and refuses to arm.
   - `../conttroller_test/droneServer.py` shows its attitude and the 4 motor outputs.
7. **First powered test:**
   - Set `BENCH = False` and upload `config.py`.
   - Hold or tether the drone, keep `THR_LIMIT` low, and bring the throttle up slowly.
   - Tune the gains.

**Revert to stock:** `M fs cp stock/main.py :main.py` then `M reset`.

---

# System overview

Autonomous flight is split across three machines. Each layer has one job, and every layer below it keeps working when the layers above drop out.

| Where | Runs | Job | Rate |
|---|---|---|---|
| **Mocap studio** | Motive + the studio's MQTT bridge (`rasticvm.internal:1883`) | Measures where the drone and the landing pad are | ~120 Hz |
| **Laptop** | `../conttroller_test/mocap_hold.py` or `track_pad.py`, plus helpers | Decides **where the drone should be**, and turns that into tilt / throttle / yaw commands | 50 Hz loop, commands sent over Bluetooth at ~33 Hz |
| **Drone** | `flight_con/` (this folder) | Holds **the tilt and throttle it is told**, keeps itself level, drives the motors, enforces failsafes | 250 Hz |

The drone never knows where it is in the room. It only knows its own tilt from its IMU. The laptop is the only part that sees the mocap, so position and height control happen there, and the result is sent to the drone as "stick" commands. The landing-pad tracking reuses the hover stack unchanged: it only decides **where** the hover target should be.

## Data passed between the parts

| Link | Format | Contents |
|---|---|---|
| Motive → MQTT → laptop | JSON on topic `rb/<rigid body>` (`rb/drone3_545`, `rb/landing_pad`) | `{"pos": [x, y, z], "rot": [qx, qy, qz, qw]}`. Metres; Motive is **Y-up** (X, Z = floor). Heading 0 = nose along +Z; clockwise = heading negative. |
| Laptop → drone (BLE, Nordic UART RX) | 8 bytes `[1, roll, pitch, yaw, throttle, button, 0, 6]` | Sticks encoded as bytes (101..154 = 0, ≤100 → −100..0, ≥155 → 0..100). Tilt stick ±100 = ±`MAX_ANGLE` (20°), yaw stick = rate ±`MAX_YAW_RATE` (120°/s), throttle stick 0..100 = 0..`THR_LIMIT` (85 %) motor power. Buttons: 24 ARM, 72 LAND, 136 KILL. |
| Drone → laptop (BLE, Nordic UART TX) | 18 × big-endian uint16, each value + 32768 | 0–2 roll/pitch/yaw ×100, 3–6 sticks received, 7 battery (10 mV), 8 altitude (unused, 0), 9–12 motor outputs (‰), 13 state (0 DISARMED, 1 ARMED, 2 LANDING), 14 loop Hz, 15–17 gyro rates (°/s ×10) |

## What each file contributes

### On the drone (`flight_con/`)

The drone code is identical for hover and for pad tracking. It always does the same thing: follow the sticks.

| File | Takes in | Passes on | Role in mocap hover / pad tracking |
|---|---|---|---|
| `config.py` | — | every constant to every module | Pins, axis mapping, gains, limits. Hover-relevant: `ANGLE_KP` / `RATE_*` (how hard it fights tilt), `THR_LIMIT` (0.85), `LEVEL_TRIM_ROLL` (+1.0° measured), `VBAT_REF` (battery compensation), `I_ENABLE_THR` (no integrator windup on the floor), failsafe limits |
| `imu.py` | raw I2C bytes from the QMI8658A (0x6A, bus 1) | `acc` (g) and `gyr` (°/s) **in body axes**, gyro bias removed | The only sensor the drone flies on. Its on-chip ~50 Hz low-pass filter (`IMU_CTRL5`) keeps prop vibration out |
| `attitude.py` | `acc`, `gyr`, `dt` | `roll`, `pitch`, `yaw` (°) | Complementary filter: the gyro gives fast changes, the accelerometer pulls back to true level. The angles feed the angle loop and the telemetry (the laptop's 20° tilt failsafe) |
| `radio.py` | BLE writes from the laptop | latest `sticks()` (rol, pit, yaw, thr), queued buttons, `link_age_s()`; sends telemetry | The only way commands get in. The hover/tracking scripts drive the drone entirely through these sticks |
| `safety.py` | buttons, tilt, link age, battery | `state` and the throttle actually allowed | Arm only when safe. Land on link loss (0.5 s) or a low battery (3.2 V for 2 s). Kill on a 60° tilt or the X button |
| `pid.py` | setpoint, measurement, `dt` | correction (fraction of throttle) | Three instances: roll rate, pitch rate, yaw rate |
| `motors.py` | throttle + roll/pitch/yaw corrections | 4 PWM duties (15 kHz), `out` for telemetry | X-quad mixer from the measured layout (`MOTOR_MIX`). Keeps corrections when a motor saturates |
| `main.py` | all of the above | motor PWM, telemetry at 20 Hz | The 250 Hz loop: buttons, IMU, attitude, safety, angle P, rate PID, TPA + battery compensation, mixer (diagram below) |
| `drone_mocap_viewer.py` | *(laptop)* MQTT JSON | `MocapSubscriber.snapshot()` → per topic: `pos`, `heading`, `tilt`, `vel` (smoothed), `rate`, `age` | The laptop's view of the room. `age` drives the dropout handling; `heading` turns room errors into drone-frame tilts |

### On the laptop (`../conttroller_test/`)

| File | Takes in | Passes on | Role |
|---|---|---|---|
| `droneServer.py` | telemetry notifications | `BleLink`: `set_sticks()`, `press()`, `snapshot()` (decoded telemetry) | Bluetooth link to the drone (`bleak`). Command rate raised to ~33 Hz by the mocap scripts |
| `fc_control.py` | keyboard | `kill()`, `fc_fields()` (state, loop Hz, gyro from telemetry), key constants | Manual keyboard flying. The mocap scripts reuse its helpers |
| `hover.py` | — | `Keys` (non-blocking key reader) | Used only for its key reader |
| `mocap_hold.py` | mocap pose, telemetry, keys | sticks to `BleLink`; `hover_thr.json`; `logs/hold_*.csv` | **Hover module.** `TakeoffSequence` (auto take-off) and `HoldController` (position/height/heading hold) |
| `track_pad.py` | mocap pose of drone **and** pad, telemetry, keys | sticks; `logs/track_*.csv` | **Tracking module.** `PadMission` moves the hold target above the pad. Reuses everything in `mocap_hold.py` |
| `hover_thr.json` | written by both modules after ≥ 5 s of steady hold | the next flight's hover-throttle estimate | Sets the take-off burst and the hold's starting throttle |

---

# Hover module (`mocap_hold.py`)

**Goal:** take off by itself, then hold a fixed point in the room (position, height, heading) within a few cm.

**How it achieves it:** a cascade of four loops, slowest and outermost first. Each loop only needs the one below it to do its job.

1. **Position → tilt** (laptop, 50 Hz, `HoldController`).
   - The position error is measured in the room, then rotated into the drone's forward/right frame using the mocap heading.
   - A PID turns it into a tilt command: `KP_XY` 5.8°/m, `KD_XY` 9.4°/(m/s), `KI_XY` 2.0, limited to ±5°.
   - The integral only builds while the drone is moving slowly, so it can't wind up during a move.
2. **Height → throttle** (laptop).
   - Throttle = the hover estimate + a PID on height error: `KP_Z` 12, `KD_Z` 12, `KI_Z` 8.
   - It's limited to −15/+10 around the hover estimate, and dithered so fractional throttle survives whole-number packets.
3. **Heading → yaw rate** (laptop): a P loop on the mocap heading (`K_YAW` 0.8, ±20).
4. **Tilt → motors** (drone, 250 Hz, `main.py`).
   - An angle P loop (`ANGLE_KP` 6) gives a rate setpoint, and the rate PIDs give corrections.
   - TPA weakens corrections above 50 % throttle, and battery compensation scales power by 3.45 V / V.
   - Then the mixer and PWM.

## Block diagram: hover

```mermaid
flowchart LR
    subgraph STUDIO["Mocap studio"]
        MOTIVE["Motive<br/>~120 Hz"] --> BROKER["MQTT broker<br/>rasticvm.internal"]
    end

    subgraph LAPTOP["Laptop: mocap_hold.py, 50 Hz"]
        SUB["drone_mocap_viewer.py<br/>MocapSubscriber"]
        FRESH{"mocap age?<br/>under 0.1 s fresh<br/>under 0.5 s alive"}
        TKO["TakeoffSequence<br/>spin-up, burst"]
        HOLD["HoldController<br/>position, height,<br/>heading PID"]
        KEYS["Keys<br/>e t h m l space"]
        HFILE[("hover_thr.json")]
        LINK["droneServer.py<br/>BleLink"]
        LOG[("logs/hold_*.csv")]
    end

    DRONE["Drone: flight_con<br/>250 Hz attitude loop<br/>(next diagram)"]

    BROKER -->|"JSON pos, rot"| SUB
    SUB -->|"pos, vel,<br/>heading, age"| FRESH
    FRESH -->|"height, climb rate"| TKO
    FRESH -->|"fresh pose"| HOLD
    FRESH -.->|"gap: coast"| HOLD
    HFILE -->|"hover throttle"| TKO
    HFILE -->|"hover throttle"| HOLD
    KEYS -->|"mode"| HOLD
    TKO -->|"throttle"| LINK
    HOLD -->|"sticks: roll,<br/>pitch, yaw, thr"| LINK
    HOLD -->|"learned hover"| HFILE
    HOLD --> LOG
    LINK <-->|"packets ~33 Hz out,<br/>telemetry 20 Hz back"| DRONE
    LINK -.->|"armed, tilt"| HOLD
```

## Block diagram: drone control loop (`flight_con/main.py`, used by both modules)

Every 4 ms (250 Hz) `main.py` runs this chain. Kill buttons are handled first in each loop.

```mermaid
flowchart LR
    RADIO["radio.py<br/>last packet"]
    IMU["imu.py<br/>QMI8658A"]
    ATT["attitude.py<br/>complementary<br/>filter"]
    BAT["Battery<br/>ADC, GPIO2"]
    SAFE["safety.py<br/>DISARMED / ARMED /<br/>LANDING"]
    ANG["angle loop<br/>P, ANGLE_KP 6<br/>+ LEVEL_TRIM"]
    RATE["pid.py x3<br/>rate PID roll,<br/>pitch, yaw"]
    COMP["TPA + battery<br/>compensation"]
    MIX["motors.py<br/>X mixer"]
    MOT[("4 motors<br/>PWM 15 kHz")]

    RADIO -->|"buttons, link age,<br/>stick throttle"| SAFE
    RADIO -->|"stick roll, pitch:<br/>angle setpoint<br/>(+-20 deg)"| ANG
    RADIO -->|"stick yaw:<br/>yaw-rate setpoint"| RATE
    IMU -->|"acc, gyr"| ATT
    IMU -->|"gyro rates"| RATE
    ATT -->|"roll, pitch"| ANG
    ATT -->|"tilt"| SAFE
    BAT -->|"volts"| SAFE
    BAT -->|"volts"| COMP
    SAFE -->|"allowed throttle"| COMP
    ANG -->|"rate setpoints"| RATE
    RATE -->|"corrections<br/>u_r, u_p, u_y"| COMP
    COMP -->|"throttle +<br/>corrections"| MIX
    MIX -->|"4 duties"| MOT
```

Back to the laptop (20 Hz, via `radio.py`): roll, pitch and yaw from `attitude.py`; the sticks received; battery; the 4 motor outputs from `motors.py`; the `safety.py` state; loop rate; and gyro rates.

## State diagram: hover (laptop, `mocap_hold.py`)

```mermaid
stateDiagram-v2
    [*] --> MANUAL
    MANUAL --> TAKEOFF: t
    MANUAL --> HOLD: h
    state TAKEOFF {
        [*] --> SPINUP
        SPINUP --> BURST: 0.25 s
        BURST --> AIRBORNE: lift-off
    }
    TAKEOFF --> HOLD: hand-off
    TAKEOFF --> MANUAL: abort
    state HOLD {
        [*] --> HOLDING
        HOLDING --> COAST: gap
        COAST --> HOLDING: data back
    }
    HOLD --> MANUAL: m, or failsafe LAND
    HOLD --> [*]: q
```

| Transition | Condition / action |
|---|---|
| MANUAL → TAKEOFF (`t`) | Drone ARMED, on the ground (under 0.10 m), mocap fresh |
| MANUAL → HOLD (`h`) | ARMED, above 0.15 m, throttle ≥ 40, mocap fresh. Target = current position |
| SPINUP → BURST | 0.25 s at hover − 20 (props up to speed). Waits during a mocap gap |
| BURST → AIRBORNE | 4 cm above the ground or rising 0.25 m/s. During a mocap gap the burst pauses at hover throttle |
| TAKEOFF → HOLD | Target 0.5 m above the take-off spot; HOLD starts from the learned hover throttle |
| TAKEOFF → MANUAL (abort) | No lift-off within 1.5 s, any key, mocap lost (throttle 0, or LAND if already bursting) |
| HOLDING → COAST | Mocap data older than 0.1 s: level, at the hover estimate, integrators paused |
| HOLD → MANUAL | `m` (throttle = hover estimate), or LAND on: gap over 0.5 s, more than 1 m from the target, above 2 m, IMU tilt over 20°, fell back after take-off, drone no longer ARMED |
| any → MANUAL | `l` LAND, space KILL |
| HOLD → end (`q`) | Kill and quit; saves `hover_thr.json` if it held steadily for ≥ 5 s |

In HOLD, `w/a/s/d` move the target 10 cm in the drone's own directions, and `↑/↓` move it 5 cm in height. `h` is ignored, because it's already holding.

## State diagram: drone safety (`safety.py`), used by both modules

```mermaid
stateDiagram-v2
    [*] --> DISARMED
    DISARMED --> ARMED: ARM button, if throttle 0, tilt under 20 deg, battery OK, link OK, BENCH off
    ARMED --> LANDING: LAND button, link lost for 0.5 s, battery under 3.2 V for 2 s
    LANDING --> DISARMED: throttle ramped down to 0.15
    ARMED --> DISARMED: KILL button, tilt over 60 deg, IMU failure
    LANDING --> DISARMED: KILL button, tilt over 60 deg
```

The laptop only sends throttle and tilt while telemetry says **ARMED**; otherwise it sends zeros.

---

# Landing-pad tracking module (`track_pad.py`)

**Goal:** take off, hover briefly, fly to `--height` (1.2 m) above the `landing_pad` rigid body, and stay above it. If the pad moves more than `--move-threshold` (0.25 m), follow it to the new spot.

**How it achieves it:** nothing new on the drone, and nothing new in the hold controller's core. A new layer, `PadMission`, sits above `HoldController` and only moves its target. It does three things:

1. **Goal.** Goal = pad position + 1.2 m up.
   - The height is clamped to 0.4–1.8 m.
   - The goal is kept within 2.5 m of the take-off point.
2. **Glide.** The hold target slides toward the goal at ≤ 0.3 m/s sideways and ≤ 0.2 m/s vertically, instead of jumping.
   - The target's own velocity is passed to `HoldController` as **feed-forward** (`target_vel`): damping acts on *drone velocity − target velocity*.
   - Without this, the drone would trail about 0.5 m behind a moving target (simulated 0.59 m vs 0.29 m).
   - Because the target never jumps, the 1 m "too far from target" failsafe still means something.
3. **Hysteresis.** On arrival, the pad's position is saved as the **anchor**.
   - Pad movements smaller than 0.25 m from the anchor are ignored, so the drone holds still while someone handles the pad.
   - A larger move starts a new glide.

## Block diagram: tracking

```mermaid
flowchart LR
    subgraph STUDIO["Mocap studio"]
        MOTIVE["Motive"] --> BROKER["MQTT broker"]
    end

    subgraph LAPTOP["Laptop: conttroller_test/track_pad.py (50 Hz)"]
        SUB["drone_mocap_viewer.py<br/>MocapSubscriber<br/>2 topics"]
        MISSION["PadMission<br/>goal = pad + 1.2 m<br/>radius and height clamps<br/>anchor and 0.25 m threshold<br/>glide 0.3 / 0.2 m/s"]
        TKO["mocap_hold.py<br/>TakeoffSequence"]
        HOLD["mocap_hold.py<br/>HoldController<br/>with target_vel feed-forward"]
        KEYS["Keys<br/>e t p m h l space<br/>up/down height"]
        LINK["droneServer.py<br/>BleLink"]
        LOG[("logs/track_*.csv")]
    end

    DRONE["Drone: flight_con<br/>same 250 Hz attitude loop as the hover module"]

    BROKER -->|"rb/drone3_545"| SUB
    BROKER -->|"rb/landing_pad"| SUB
    SUB -->|"pad pos, pad age"| MISSION
    SUB -->|"drone pos, vel, heading, age"| MISSION
    SUB -->|"drone pos, vel, heading, age"| HOLD
    SUB -->|"drone height, climb rate"| TKO
    KEYS -->|"start, pause, height"| MISSION
    TKO -->|"lift-off, hand-off"| MISSION
    MISSION -->|"target xyz,<br/>target velocity"| HOLD
    TKO -->|"throttle"| LINK
    HOLD -->|"roll, pitch, yaw, throttle sticks"| LINK
    LINK -->|"8-byte packets"| DRONE
    DRONE -->|"telemetry: state, tilt, motors, battery"| LINK
    LINK -->|"state, IMU tilt"| HOLD
    MISSION --> LOG
```

## State diagram: tracking

```mermaid
stateDiagram-v2
    [*] --> WAIT
    WAIT --> TAKEOFF: t
    TAKEOFF --> FLYING: lift-off
    TAKEOFF --> WAIT: abort
    state FLYING {
        [*] --> HOVER
        HOVER --> TRANSIT: ready
        TRANSIT --> TRACK: arrived
        TRACK --> TRANSIT: pad moved
    }
    FLYING --> MANUAL: m
    MANUAL --> FLYING: h
    FLYING --> WAIT: land, kill, failsafe
    MANUAL --> WAIT: land, kill
```

| Transition | Condition / action |
|---|---|
| WAIT → TAKEOFF (`t`) | ARMED, on the ground, drone **and** pad mocap fresh |
| TAKEOFF → FLYING | Lift-off (same `TakeoffSequence` as the hover module); hold 0.5 m above the take-off spot |
| HOVER → TRANSIT (ready) | At take-off height (within 0.1 m) for `--hover-s` 1 s, and the pad visible |
| TRANSIT | Goal = pad + 1.2 m, re-read every loop (follows a moving pad). Target glides ≤ 0.3 m/s sideways, ≤ 0.2 m/s vertically, with velocity feed-forward |
| TRANSIT → TRACK (arrived) | Target on the goal, drone within 0.12 m of it and slower than 0.15 m/s. The pad position becomes the **anchor** |
| TRACK → TRANSIT (pad moved) | Pad more than 0.25 m from the anchor (sideways or in height), or ↑/↓ changed the height |
| Pad lost / `p` pause | Stay in the current state, target frozen (hold in place); resume when the pad is back / `p` again |
| FLYING → MANUAL (`m`) | Throttle = hover estimate; `h` re-engages hold where it is and continues from HOVER |
| FLYING → WAIT | `l` LAND, space KILL, or failsafe LAND: mocap gap over 0.5 s, more than 1 m from the target, above 2.1 m, tilt over 20°, not ARMED |

Failsafes in HOVER, TRANSIT and TRACK are the hover module's: coast through mocap gaps under 0.5 s, then land. The drone also lands if it is more than 1 m from the current target, above 2.1 m, tilted more than 20°, or no longer armed. When the **pad** drops out of the mocap (data older than 0.3 s), the drone only stops moving the target and holds; it continues once the pad reappears.

## Known issue

If the three drone markers form a near-symmetric triangle, Motive can fit the rigid body with its heading about **180° wrong**. The position controller then steers backwards and the drone accelerates away from the target. That happened in `track_20261122-145830.csv`, where the 1 m box landed it after 1.3 s. The fix is a clearly lopsided marker triangle, and checking in the viewer that a full hand rotation turns the heading smoothly with no jumps.
