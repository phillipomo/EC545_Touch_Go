# camera: ESP32-S3-CAM v1.2 (downward camera)

The board is an ESP32-S3 (8 MB flash, 8 MB octal PSRAM) with an **OV3660** sensor. It runs MicroPython v1.27 with
[micropython-camera-API](https://github.com/cnadler86/micropython-camera-API) v0.6.2
(`ESP32_GENERIC_S3-SPIRAM_OCT` build). Under MicroPython it shows up on USB as an Espressif CDC port; on this PC that is COM9.

| File | Where it runs | Role |
|---|---|---|
| `main.py` | board | Boot program: runs the mode in `mode.txt` (`wifi` or `fake`, see below) |
| `cam_wifi.py` | board | Hotspot + UDP feed + MJPEG browser preview (bench debugging) |
| `drone_link.py` | board | Pose packets to the drone on UART1 per "Camera -> drone data spec (v1)", plus the fake-packet generator |
| `dronecam.py` | PC | UDP receiver (`DroneCam().wait()` gives the newest frame), link tester, `--view` live view |
| `tag_pose.py` | PC | pupil-apriltags detection + camera pose in the spec's tag frame + packet encoder; live tool |
| `test_tag_pose.py` | PC | Checks the pose conventions against the spec's sanity checks with rendered tags |
| `tags/` | - | Official tag36h11 id 0 image (print this one; OpenCV's generated version differs) |
| `cam_usb.py` | board | Pin map + streaming frames over USB (slow, for bench use) |
| `cam_viewer.py` | PC | USB viewer: starts `cam_usb` and shows it at http://localhost:8080 |
| `backup/` | - | Full 8 MB dump of the factory firmware, git-ignored |

PC tools that need pupil-apriltags/OpenCV use the Python 3.13 venv in `camera/.venv`. pupil-apriltags has no Python 3.14 wheel. To rebuild it:
`py -3.13 -m venv .venv` then `.venv/Scripts/python -m pip install pupil-apriltags opencv-python numpy pyserial`.

## Board modes (`mode.txt`)
| Mode | What runs | Wi-Fi |
|---|---|---|
| `wifi` (default) | `cam_wifi`: video streaming for the bench | on (hotspot) |
| `fake` | `drone_link.run_fake()`: fake pose packets on UART1 at ~31 Hz for drone-side wiring tests | **off** |

- **Switch modes:** `mpremote connect COM9 exec "f=open('mode.txt','w'); f.write('fake'); f.close()" + reset` (write `wifi` instead to switch back). Close the file: without `f.close()` MicroPython saves an empty file.
- **Rescue:** hold **BOOT** while pressing RESET to force `wifi` mode for that boot.
- **Fake pattern** (20 s cycle): x = 200 sin(2πt/8) mm, y = 150 cos(2πt/8) mm, z = 1000 + 300 sin(2πt/20) mm, yaw = 30° sin(2πt/12), tag 0, quality 100, age 30 ms. The last 2 s of every 10 s send "no tag" (flags 0, pose 0).
- **UART wiring:** board GPIO14 (TX) → drone RX, board GPIO38 (RX) ← drone TX (unused for now), plus a shared GND. 115200 8N1, 3.3 V.
  - GPIO38 has a pull-up on this board (probably the SD-card CMD line). That's fine for UART RX, but don't use an SD card.
  - Packets were checked byte-for-byte against the spec's reference code using the UART's internal loopback.

## Wi-Fi hotspot (default at power-up)
On the PC, join Wi-Fi **`DroneCam-545`** with password **`touchgo545`** (channel 11). This network has no internet access.

- **Watch it:** run `python camera/dronecam.py --view`. It opens http://localhost:8081, which shows the UDP feed in your browser (measured 41.5 fps) and needs no extra packages.
- **Tracker feed (use this for AprilTags):** UDP port 5005. Each frame is one datagram, and lost frames are skipped, so there are no TCP stalls.
  ```python
  from dronecam import DroneCam      # camera/dronecam.py
  cam = DroneCam()
  f = cam.wait(timeout=1.0)          # newest frame or None
  gray = f.decode()                  # numpy HxW uint8 (needs opencv-python)
  ```
  To check the link, run `python camera/dronecam.py`, which prints received fps and lost frames.
- **Direct browser page:** http://192.168.4.1/ (also `/stream`, `/snapshot.jpg`, `/status`). It uses TCP, so it only gets about 10 fps on a laptop. Use it to check the camera works, not for watching.
- **`/status`** shows the camera fps and the **delivered** fps: the UDP rate is what the PC reports it actually receives, and the browser rate counts frames actually handed to the browser.

**Default: 240x176 grayscale, about 44 fps, full field of view.** Over the air to the laptop it measured **42.6 fps received with 1.3% loss** (95% of frame gaps ≤ 49 ms). Settings are at the top of `cam_wifi.py`:

| SIZE | fps @ XCLK 40 MHz | Notes |
|---|---|---|
| `HQVGA` 240x176 | ~44 | default, full FOV |
| `QQVGA` 160x120 | ~44 | full FOV, fewer pixels: only worth it if the tag stays big |
| `R240X240` | ~49 | center crop (narrower FOV) |
| `QVGA` 320x240 | ~20 | slow sensor mode |
| `HVGA` 480x320 | ~17 | encode-limited |

- **Overclock:** the sensor's frame rate scales with `XCLK_MHZ`. 40 MHz is overclocked (the OV3660 is rated ~24 MHz), but the images were checked and are clean. If you ever see torn or garbage frames, set `XCLK_MHZ = 24` (about 30 fps).
- **Grayscale:** AprilTag detection only uses brightness. Grayscale also gives half-size JPEGs (~2.6 KB per frame).
- **Idle:** the camera only captures while someone is subscribed or watching.

### Wi-Fi troubleshooting (all of these were real problems here)
| Symptom | Cause | Fix |
|---|---|---|
| Stream dead or under 1 fps, but the board says ~44 fps | The **40 MHz camera clock jams Wi-Fi channel 6**: its harmonic at 2440 MHz is inside ch6, and ch6 gave 0 frames. | `CHANNEL = 11` (the default now) or 1. Never use 5-7 with XCLK 40. If you change `XCLK_MHZ`, recheck which channels its harmonics land on. |
| Large gaps or loss, even ~40% | Windows laptop Wi-Fi **power saving** (and running on battery) makes the radio doze. | Plug in. In an admin PowerShell, run `Set-NetAdapterAdvancedProperty -Name 'Wi-Fi' -DisplayName 'Power Saving' -DisplayValue 'Disabled'` (already done on Ethan's laptop). |
| Browser page laggy while UDP is smooth | TCP resends every lost packet and stalls; the board can't skip ahead. | Use `dronecam.py --view` or the UDP feed. |
| `ping 192.168.4.1` shows 100-1000 ms | The laptop radio dozes when nothing is arriving. | Harmless: while the stream flows, the radio stays awake. |
| Bluetooth audio playing | The laptop's Wi-Fi card shares its 2.4 GHz antenna with Bluetooth. | Avoid streaming BT audio during flights (not proven to matter, but it can't help). |

## USB viewer (tethered, ~2.5 fps)
Run `python camera/cam_viewer.py` and add `--size`, `--quality`, `--vflip` or `--hmirror` as needed. It stops the hotspot program; press the board's RESET button (or run `mpremote connect COM9 reset`) to go back to Wi-Fi mode.

## Upload / maintenance
```
mpremote connect COM9 fs cp camera/cam_usb.py :cam_usb.py
mpremote connect COM9 fs cp camera/cam_wifi.py :cam_wifi.py
mpremote connect COM9 fs cp camera/main.py :main.py
mpremote connect COM9 reset
```
`mpremote` interrupts `main.py` automatically.

## Known quirks
- **Hardware JPEG fails** on this board ("Failed to capture initial frame") at every size, buffer count and clock tried. The sensor runs in RGB565 and the ESP32 encodes JPEG in software (`jpeg.Encoder`). The factory firmware did the same.
- **USB is slow (~13 KB/s)** because MicroPython's USB console path is slow on this build. Use Wi-Fi for anything real.
- **QVGA is slower than HQVGA and HVGA** because the OV3660 driver uses a slower sensor mode for it.
- **Pin map** (D0..D7 = 11,9,8,10,12,18,17,16; VSYNC 6, HREF 7, PCLK 13, SDA 4, SCL 5, XCLK 15) was verified with captured images.

## Restore the factory firmware
```
esptool --port COMx write-flash 0 camera/backup/esp32s3cam_factory_8MB.bin
```

## Tag pose (pupil-apriltags, PC side for now)
`tag_pose.py` turns detections into what the spec asks for: the camera's position in the tag frame, p = -R^T t (X = tag right, Y = tag top, Z = up), plus the spec's yaw.
- **Live:** join DroneCam-545, then run `.venv/Scripts/python tag_pose.py --tag-size <black-square edge in m> [--show]`.
- **Uncalibrated for now:** until `calib.json` exists, intrinsics come from a guessed 62° horizontal FOV, so distances will be off.
- **Self-test:** `.venv/Scripts/python test_tag_pose.py`. It renders the official tag at known poses and checks the spec's sanity rules. Measured: directions and yaw are correct, z is within 0.7%, and yaw within 0.4°.

**Accuracy limit to discuss with the drone team.** From a small tag seen nearly face-on, the tilt (R) is weakly measurable. p = -R^T t multiplies that tilt error by the height, and it's worst when the camera is centred above the tag. Simulated x/y error over random poses (≤5° tilt, 240x176, f = 200 px):

| Tag, height | Tilt from the tag (spec v1) | Tilt from the drone's IMU |
|---|---|---|
| 0.20 m, 1.0 m | median 22 mm, worst 10% 56 mm | ~1 mm (+ IMU error: ~17 mm per degree at 1 m) |
| 0.20 m, 1.5 m | median 40 mm, worst 10% 144 mm | ~1 mm |
| 0.15 m, 2.0 m | median 60 mm, worst 10% 394 mm | ~3 mm |
| 0.40 m, 1.0 m | median 15 mm, worst 10% 46 mm | ~2 mm |

Also, below about 0.5 m a 0.2 m tag no longer fits in the view (about 0.35 m tall at 0.4 m), so the final descent needs a smaller second tag.
