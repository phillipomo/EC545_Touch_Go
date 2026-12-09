# Camera → drone data spec (v1.1)

This is what the drone needs from the ESP32-S3 CAM board for every camera frame, and how to send it.

**Changes in v1.1:**
- The camera takes its tilt from the drone's IMU, sent to the camera's GPIO41 (moved from GPIO38, which isn't on the camera board's header).
- Bytes 18–21 are now reserved.
- Flag bit 2 is new.
- The tag packet's byte layout and version byte are unchanged.

## What to send: where the camera is relative to the tag
Send the camera's position **in the tag's frame**. Don't send the tag's position in the camera's frame.

Why it matters: the drone tilts up to about 5° whenever it moves. At 1.0 m, a 5° tilt moves the tag in the image by about 9 cm. In camera coordinates, every tilt would look like the drone sliding sideways, and the controller would fight a move that never happened. Inverting the pose removes the tilt:

- The detector gives **t**, the tag's position in camera coordinates.
- Build the camera's orientation **R** (tag → camera) from:
  - **tilt (roll and pitch) from the drone's IMU** (see *Drone → camera: attitude* below);
  - **yaw from the tag**.
- The camera's position in the tag frame is **p = −Rᵀ · t**.

Don't take the tilt from the tag's own rotation. When the tag is small in the image it is imprecise, and worst when the camera is centred over the tag. Your simulation with a 20 cm tag (your later run with the 160 mm tag, tag-tilt method: 6 / 17 mm at 0.6 m, 30 / 80 mm at 1.0 m):

| Height | Error with the tag's tilt (median / worst 10 %) | Error with the IMU's tilt |
|---|---|---|
| 1.0 m | 22 / 56 mm | about 1–3 mm, plus about 17 mm per degree of IMU error |
| 1.5 m | 40 / 144 mm | |

**Fallback:** if no drone attitude has arrived in the last 50 ms, use the tag's tilt and set flag bit 2.

## The tag frame (convert to this, whatever your library uses)
- **Origin:** the centre of the tag.
- **X:** toward the tag's **right** edge (as printed, looking at it).
- **Y:** toward the tag's **top** edge.
- **Z:** up, out of the tag face, toward the camera. So **z = height above the tag**, always positive.
- **Yaw:** the angle from the tag's +Y to the direction of the **top of the image**, projected onto the tag. **Counter-clockwise looking down is positive.** Range −180° to +180°.
- Bytes 18–21 of the packet are reserved: send 0. (v1 had an ambiguous roll/pitch here, which the drone never used.)

### Sanity check before connecting to the drone
| Do this | Expect |
|---|---|
| Hold the camera 1 m straight above the tag, top of the image toward the top of the tag | x ≈ 0, y ≈ 0, z ≈ 1000 mm, yaw ≈ 0 |
| Slide toward the tag's right edge | x increases |
| Slide toward the tag's top edge | y increases |
| Turn the camera counter-clockwise (seen from above) | yaw increases |
| Hold it at 0.5 m, then 1.0 m (measured with a tape) | z reads 500 and 1000 within about 2 % (otherwise the tag size or calibration is off) |
| On the drone, with the drone sending attitude: tip it 5° right side down, keeping the camera over the same spot | x and y change by less than about 1 cm (a 5° tilt mistaken for movement would be about 9 cm at 1 m) |

## Wiring and UART
| CAM board | Drone board |
|---|---|
| GPIO14 (UART1 TX) | GPIO18 (RX) |
| GPIO41 (UART1 RX) | GPIO17 (TX): the drone's roll and pitch, about 125 Hz |
| GND | GND |

- 3.3 V logic. 115200 baud, 8N1. MicroPython: `UART(1, 115200, tx=14, rx=41)`.
- Keep debug prints on USB, never on UART1.
- The CAM board is powered from the drone battery (BAT pin to battery +), not from the drone's 3.3 V pin.

## Packet: 23 bytes, little-endian, one per processed frame
| Byte | Type | Field | Notes |
|---|---|---|---|
| 0–1 | 2 bytes | sync | `0xAA 0x55` |
| 2 | u8 | version | `1` |
| 3 | u8 | flags | bit 0 = tag found and pose valid; bit 1 = more than one tag seen; bit 2 = tilt taken from the tag (no fresh drone attitude) |
| 4–5 | u16 | seq | +1 for every frame processed, wraps at 65535 |
| 6–7 | u16 | age_ms | Time from image capture to writing this packet |
| 8 | u8 | tag_id | |
| 9 | u8 | quality | Decision margin, clamped to 0–255 |
| 10–11 | i16 | x_mm | Camera position in the tag frame |
| 12–13 | i16 | y_mm | |
| 14–15 | i16 | z_mm | Height above the tag |
| 16–17 | i16 | yaw_cdeg | Hundredths of a degree |
| 18–19 | i16 | reserved | Send 0 |
| 20–21 | i16 | reserved | Send 0 |
| 22 | u8 | checksum | `sum(bytes 2..21) & 0xFF` |

Reference code (MicroPython; the same function is in `cam_test_sender.py`):

```python
import struct
from machine import UART
uart = UART(1, 115200, tx=14, rx=41)

def pack(seq, age_ms, found, tag_id, quality, x_mm, y_mm, z_mm, yaw_cdeg, roll_cdeg=0, pitch_cdeg=0):
    # roll_cdeg / pitch_cdeg = the reserved bytes 18-21: leave them 0
    body = struct.pack("<BBHHBBhhhhhh", 1, 1 if found else 0, seq & 0xFFFF, max(0, min(65535, age_ms)),
                       tag_id & 0xFF, max(0, min(255, quality)), x_mm, y_mm, z_mm, yaw_cdeg,
                       roll_cdeg, pitch_cdeg)
    return b"\xAA\x55" + body + bytes((sum(body) & 0xFF,))

uart.write(pack(seq, age_ms, True, 0, margin, x, y, z, yaw))
```

## Drone → camera: attitude (GPIO41)
The drone sends its IMU roll and pitch every 8 ms (about 125 Hz). Use them as the camera's tilt in place of the tilt from the tag.

**Packet: 10 bytes, little-endian.**
| Byte | Type | Field | Notes |
|---|---|---|---|
| 0–1 | 2 bytes | sync | `0xAA 0x57` |
| 2 | u8 | seq | +1 per packet, wraps at 255 (spot lost packets) |
| 3–4 | u16 | t_ms | Drone clock in ms, wraps at 65535 |
| 5–6 | i16 | roll_cdeg | Hundredths of a degree. **+ = drone's right side down** |
| 7–8 | i16 | pitch_cdeg | Hundredths of a degree. **+ = drone's nose down** |
| 9 | u8 | checksum | `sum(bytes 2..8) & 0xFF` |

**Axes:**
- The image top faces the drone's nose, and the image right faces the drone's right side.
- Roll is rotation about the drone's forward axis (the image-up axis).
- Pitch is rotation about its right axis (the image-right axis).
- If the camera is mounted any other way, tell us and convert accordingly.

**Level = the surface the drone booted on.** The drone calibrates level at power-up, so power it up on level ground. A 2° slope at boot becomes a 2° tilt error, about 3.5 cm at 1 m.

**Timing: match the tilt to the image.** The drone tilts fast, up to about 40°/s while correcting. A 10 ms mismatch costs about 7 mm.
1. Time-stamp each attitude packet with your own clock when it arrives. The wire adds under 1 ms.
2. Keep the last about 200 ms of them.
3. For each image, interpolate roll and pitch at that image's capture time.
4. If the newest attitude is more than 50 ms old, use the tag's tilt and set flag bit 2.

Reference decoder (MicroPython or Python):

```python
import struct

def att_unpack(b, i=0):
    # -> (seq, t_ms, roll_deg, pitch_deg) or None
    if len(b) - i < 10 or b[i] != 0xAA or b[i + 1] != 0x57:
        return None
    if sum(b[i + 2:i + 9]) & 0xFF != b[i + 9]:
        return None
    seq, t_ms, r, p = struct.unpack_from("<BHhh", b, i + 2)
    return seq, t_ms, r / 100.0, p / 100.0
```

Read the RX buffer without blocking, scan for `AA 57`, and drop packets whose checksum fails. The drone's encoder is `att_pack_into()` in `tag_nav/drone/tagport.py`.

## Rules
1. **Send a packet for every frame, even with no tag in view.** Set flags = 0 and the pose fields to 0. The drone tells "no tag" apart from "camera stopped" this way.
2. **Send as soon as the detection finishes**, without buffering or batching.
3. **Rate: at least 25 Hz, steady.** In simulation, 30 Hz holds about 2 cm horizontally and 3 cm in height. At 15 Hz the height error grows to about 19 cm.
4. **age_ms under about 60 ms**, and accurate. The drone uses it to time-stamp each measurement.
5. **Landing-pad tag ID 0** (`TAG_ID` in `tag_config.py`). If several tags are visible, send tag 0.
6. **Pose accuracy depends on:**
   - the tag size: the edge of the black square, not the white border;
   - a camera calibration (fx, fy, cx, cy) done at the resolution you actually run.
7. **Mounting:** camera pointing straight down, with the top of the image toward the drone's nose. If it has to be mounted differently, tell us: it's one setting on our side, and you'll need to convert the drone's roll and pitch to the camera's axes.
8. **Flight heights:** the tag is tag36h11 ID 0 with a 160 mm black square; the camera is 240×176, focal length 302 px (43° wide), about 44 fps. The drone takes off next to the pad to 1.0 m, where the tag is already in view, then holds at 1.0 m above the tag. At 0.6 m the tag would leave the picture after about 4 cm of drift with 5° of tilt; at 1.0 m after about 12 cm. Below about 0.45 m the tag barely fits; landing will need a second, smaller tag later.
9. **Wi-Fi:** turn off video streaming for flights. It shares 2.4 GHz with the drone's Bluetooth link, and the drone lands itself after 0.5 s without commands.

## Test before detection is ready
Run `tag_nav/cam_test_sender.py` on the CAM board:

```
mpremote connect <cam port> run tag_nav/cam_test_sender.py
```

It sends correctly formatted fake packets at 30 Hz: a camera circling the tag at 1 m, with every 15th frame "no tag". That tests the wiring and our side end to end.

## Please send us
- Tag family, printed size of the black square, and tag ID.
- Camera resolution, field of view and calibration values.
- How the camera is mounted: which way the image top faces, and its offset from the drone centre in cm (forward / right / down).
- Measured frame rate and age_ms.
