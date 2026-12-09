# tag_nav: hover over the pad using the drone's own camera

This folder replaces Motive with the drone's own camera. An ESP32-S3 CAM board on the drone finds the AprilTag on the landing pad and sends its pose to the drone over UART. The drone forwards each reading to the laptop over Bluetooth. The laptop then runs the same flight-tested `HoldController` as `mocap_hold.py`, fed by the camera instead of mocap.

Positions are measured **from the tag**, so "hover 1.0 m over the pad" is simply the target (0, 1.0, 0). If the pad moves, the drone follows without any pad-tracking logic.

```
CAM board --UART 115200, 23 B/frame--> drone (flight_con) --BLE notify, 20 B--> laptop
  AprilTag pose                        tagport.py polls UART            tag_source.py: frame conversion,
  (camera in tag frame)                in the 250 Hz loop, forwards     filter, freshness -> HoldController
          ^                            immediately                     (tag_hold.py)  --sticks--> drone
          '---- UART, 10 B at 125 Hz: the drone's IMU roll/pitch ----'
```

The camera takes its tilt from the drone's IMU rather than from the tag. A small tag gives an imprecise tilt, worst when the camera is centred over it. The camera team's simulation at 1 m: 22 mm median error with the tag's tilt, about 1–3 mm with the IMU's.

## Files
| File | Runs on | Role |
|---|---|---|
| `PROTOCOL.md` | — | Camera → drone spec: frames, packet, wiring, rules. The copy for the camera side. |
| `cam_test_sender.py` | CAM board | Fake packets (circling camera) to test the link before detection works. Its `pack()` is the reference encoder. |
| `drone/tagport.py` | drone | Non-blocking UART reader and parser (resyncs after garbage or bad checksums), the 10-byte attitude packet sent back to the camera, and the 20-byte BLE forward format. Also imported by the laptop code and tests. |
| `tag_config.py` | laptop | Every camera setting: tag ID, sign fixes, camera mount offsets, freshness limits, filter, the camera damping gain, and the tag-on-pad calibration. |
| `tag_source.py` | laptop | Turns forwarded packets into the controller's position, heading and velocity (`snapshot()` has the same shape as a mocap body). Also has `glide()` and the pad-frame helpers. |
| `tag_compare.py` | laptop | Stage 2: records camera and mocap together, then reports latency, mirrored axes, scale, rotation, yaw sign and offset, height offset and the remaining error. |
| `tag_dry.py` | laptop | Stage 1b: dry run with the motors off. Runs the real camera → drone → controller chain and shows, in the drone's own directions, which way it would tilt, climb and turn. Never arms. `--fake` runs without hardware. |
| `tag_hold.py` | laptop | The flight script: take off on mocap, then hold over the tag on the camera, with mocap as a safety net. Also has `--shadow` and `--no-mocap`. |
| `sim/tag_sim.py` | laptop | Simulated flight at 30 Hz with noise, latency and dropouts. It chose the filter and gain settings. |
| `tests/test_tag_nav.py` | laptop | Offline unit tests: packets, parser resync, sequence wrap, BLE routing, frames, filter, glide, dry-run directions, compare analysis. |
| `tests/offline_tag_hold.py` | laptop | Runs `tag_hold.py` end to end against a simulated drone, mocap and camera with scripted keys (about 2 min). |

### Changes outside this folder (all off by default)
| File | Change |
|---|---|
| `flight_con/config.py` | `TAG_UART = False`, `TAG_TX = 17`, `TAG_RX = 18`, `TAG_BAUD = 115200`, `TAG_ATT_EVERY = 2` |
| `flight_con/main.py` | If `TAG_UART`: create a `TagPort`; every loop, `poll()` it and forward each new packet with `radio.send_tag()`; every 2nd loop, send roll/pitch to the camera (`send_attitude()`) |
| `flight_con/radio.py` | `send_tag()`: a separate notification that never switches telemetry to short mode |
| `conttroller_test/droneServer.py` | `_store()` routes 20-byte packets starting `'T'` to `link.tag_callback` (telemetry is 18 or 36 bytes) |

## Frames
- **Tag frame** (sent by the camera): X = tag's right edge, Y = tag's top edge, Z = up. Yaw is measured from tag +Y to image-up, counter-clockwise positive.
- **Controller frame** (the Motive conventions that `HoldController` already uses): x, z = floor, y = up. Heading 0 = nose along +z, counter-clockwise positive, nose = (sin h, cos h).
- **Conversion** (`tag_source.TagSource.to_ctrl`):
  - x = −X, z = Y, height = Z, heading = yaw + `CAM_YAW_OFFSET_DEG`;
  - then the camera mount offset is removed.
  - If stage 2 finds a mirrored axis or reversed yaw, flip `SIGN_X` / `SIGN_Y` / `SIGN_YAW`.

## Simulation results (`sim/tag_sim.py`)
The camera is about 4× slower and much noisier than mocap. Two changes came out of the simulation.

**1. Per-axis filter settings.** The alpha-beta filter uses different settings for each axis:
- Horizontal: `ALPHA_XY` 0.2, `BETA_XY` 0.05, which smooths heavily.
- Height: `ALPHA_H` 0.3, `BETA_H` 0.12, quicker. The height loop needs a fresher velocity for its damping.

**2. Lower damping on the camera.** Horizontal damping in camera hold is `KD_XY` 5.6, against mocap's 9.4. With the camera's noise, mocap's damping mostly amplifies the noise. Mocap hold keeps its flight-tested 9.4.

**Latency prediction (`LEAD`)** gave no benefit, so it is off.

| Simulated camera | Horizontal RMS | Height RMS |
|---|---|---|
| Mocap-like (120 Hz, 1 mm, no latency) | 1.8 cm | 1.2 cm |
| **Expected: 30 Hz, 20/30 mm noise, 40 ms + BLE, 5 % lost** | **1.9 cm** | **3.2 cm** |
| Pad pushed at 0.2 m/s for 4 s | 2.6 cm (22 cm max while following) | 3.6 cm |
| 40/60 mm noise | 4.5 cm | 8.0 cm |
| 100 ms camera latency | 2.4 cm | 3.6 cm |
| 20 % frames lost | 2.2 cm | 3.7 cm |
| 15 Hz | 3.9 cm | **18.6 cm**: needs at least 25 Hz |

## Safety in `tag_hold.py`
**Modes:** MANUAL → TAKEOFF (on mocap, to 1.0 m) → HOLD_MOCAP → HOLD_TAG, once the tag has been steady for 0.5 s.

Take off **next to the pad**. The camera sees 43° × 32° (240×176, focal length 302 px). At 1.0 m the 160 mm tag stays fully in view within about 0.2 m of the lens axis, so taking off next to the pad puts it in view with no search. It then holds 1.0 m above the tag. Lower is more accurate but leaves little room: at 0.6 m the tag leaves the picture after about 4 cm of drift with 5° of tilt (about 12 cm at 1.0 m), and below about 0.45 m it barely fits.

**In HOLD_TAG:**
| Condition | Action |
|---|---|
| Tag gap under 0.15 s | Normal |
| Tag gap 0.15–0.5 s | Coast: level, at the hover throttle |
| Tag gap over 0.5 s | Fall back to **HOLD_MOCAP** where it is, or **LAND** without mocap |
| Camera and mocap disagree by more than 0.3 m (drone relative to pad) for 0.3 s | Fall back to HOLD_MOCAP |
| More than 1 m from the target, or above 2 m (camera) | LAND |
| IMU tilt over 20°, or the drone disarms | LAND / MANUAL |

**The disagreement check:**
- Until `PAD_TAG_ROT_DEG` is set from stage 2, it can only compare the **distance** from the pad, which can't see a mirrored axis. Set it before stage 5.
- After 3 fallbacks it stops switching back to the camera.

**Hover throttle:** learned hover is saved to the shared `conttroller_test/hover_thr.json`. The drone is heavier with the camera, so re-learn it (fly `mocap_hold.py` or `tag_hold.py` once) whenever the camera is added or removed.

## Procedure
`M` = `.venv/bin/mpremote connect /dev/cu.usbmodemXXXX` (check the port with `ls /dev/cu.usbmodem*`).

### 0. Offline checks (no hardware)
```
.venv/bin/python tag_nav/tests/test_tag_nav.py
.venv/bin/python tag_nav/tests/offline_tag_hold.py
.venv/bin/python tag_nav/sim/tag_sim.py --sweep
```

### 1. Bench link (props off, `BENCH = True`)
1. Wire CAM GPIO14 → drone GPIO18, CAM GPIO41 ← drone GPIO17, GND–GND. Power the CAM board from the battery.
2. Set `TAG_UART = True` in `flight_con/config.py`, then upload:
   ```
   M fs cp tag_nav/drone/tagport.py :tagport.py
   M fs cp flight_con/config.py flight_con/radio.py flight_con/main.py :
   M reset
   ```
   On boot the drone prints `flight_con: camera UART on, rx 18 tx 17`.
3. Run `cam_test_sender.py` on the CAM board, then `.venv/bin/python tag_nav/tag_compare.py --no-mocap`. On the status line, check that the camera position circles at about 30 Hz and the lost-frames figure stays near 0 %.
4. Check that the drone's loop rate (`droneServer.py`, telemetry field 14) still reads about 250 Hz. The UART now carries the tag packets in and the attitude packets out.
5. Ask the camera side to confirm they receive the attitude packets at about 125 Hz, with roll + when the right side is tipped down and pitch + when the nose is tipped down. Boot the drone on level ground: it calibrates level at power-up.

### 1b. Dry run: how the controller would respond (motors off, `BENCH = True`)
With the real detector running on the CAM board:
```
.venv/bin/python tag_nav/tag_dry.py --send-sticks
```
The script never presses ARM. Carry the drone over the tag and check each row:

| Do | The display should say | If wrong, fix in `tag_config.py` |
|---|---|---|
| Hold it centred over the tag, 1.0 m up, and press `z` | Commands about 0, thr ≈ hover | |
| Move it 20 cm to the drone's own left | roll + (RIGHT) | `SIGN_X` |
| Move it 20 cm forward (nose direction) | pitch − (BACK) | `SIGN_Y` |
| Lower it to 0.8 m / raise it to 1.2 m | thr above hover (CLIMB) / below (DESCEND) | Height or tag size wrong if way off |
| Turn it clockwise, seen from above | yaw − (turn CCW) | `SIGN_YAW` |
| Left/right and forward/back responses swapped | | `CAM_YAW_OFFSET_DEG` (±90) |
| Tip it about 10° with the camera over the same spot | Position moves under about 2 cm | IMU tilt not used by the camera |
| Move it quickly sideways | Tilt opposes the motion | |

The bottom line shows the drone's state, its loop rate, and the sticks it received. With the camera UART on, the loop rate should still be about 250 Hz. Logs go to `tag_nav/logs/tagdry_<time>.csv`.

### 2. Check against mocap (carry the drone by hand)
1. Run `tag_compare.py` with the real camera code. Carry the drone over the pad for about a minute: heights 0.3–1.5 m, all around the tag, and turn it a few times. Then Ctrl+C.
2. Act on the report. Fix any mirror or yaw sign first, then re-check the same recording:
   ```
   .venv/bin/python tag_nav/tag_compare.py --analyze tag_nav/logs/tagcmp_<time>.csv
   ```
   Then set `CAM_YAW_OFFSET_DEG`, `PAD_TAG_ROT_DEG` and `PAD_TAG_OFFSET_M`.
3. Goal: scale 1.00 ± 0.05, residual under 3 cm, yaw scatter under 3°.

### 3. Shadow flights (fly on mocap, log the camera)
```
.venv/bin/python tag_nav/tag_hold.py --shadow
```
Press `e`, then `t`. It takes off on mocap, then glides to 1.0 m over the pad, still on mocap, and follows it. The camera is only logged. Check the log for camera dropouts, noise with vibration, and the heights where the tag stays visible. The status line shows the camera-vs-mocap gap live.

### 4. Retune if needed
Put the measured noise, rate and latency into `sim/tag_sim.py` (`run()` arguments) and re-check the filter and `KD_XY`.

### 5. Fly on the camera, with mocap as the safety net
```
.venv/bin/python tag_nav/tag_hold.py
```
Put the drone next to the pad and press `e`, then `t`. It takes off to 1.0 m, sees the tag and switches to HOLD_TAG by itself. Use `up`/`down` to change the height over the tag, `b` to go back to mocap, `g` to go to the camera, `l` to land and space to kill.

### 6. Camera only
```
.venv/bin/python tag_nav/tag_hold.py --no-mocap
```
Fly up by hand (`e`, throttle up) until the tag is in view, then press `h`. Without mocap, losing the tag for 0.5 s lands the drone.

### 7. Later
- **Search for the tag:** if the tag isn't in view after take-off, climb to widen the camera's view until it is found. For now the drone takes off next to the pad, so no search is needed.
- **Landing:** below about 0.45 m the 160 mm tag doesn't fit in view, so the final descent needs a second, smaller tag.
- **On-board control:** port `HoldController` and `TagSource` into the drone firmware at 50 Hz. That removes the laptop and the Bluetooth round trip (about 30–60 ms).

## Logs (`tag_nav/logs/`)
- `tagcmp_*.csv`: one row per camera frame (raw x/z/y in mm, yaw in centidegrees) and per mocap sample (drone in the pad frame).
- `taghold_*.csv`, one row per control step:
  - mode, key presses;
  - raw tag packet fields, filtered camera position and velocity;
  - mocap drone and pad positions, camera-vs-mocap gap;
  - target, errors, commands sent;
  - IMU roll/pitch, motor outputs, battery voltage, notes.
