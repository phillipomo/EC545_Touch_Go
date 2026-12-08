# camera: ESP32-S3-CAM v1.2 (downward camera)

The board is an ESP32-S3 (8 MB flash, 8 MB octal PSRAM) with an **OV3660** sensor. It runs MicroPython v1.27 with
[micropython-camera-API](https://github.com/cnadler86/micropython-camera-API) v0.6.2
(`ESP32_GENERIC_S3-SPIRAM_OCT` build). Under MicroPython it shows up on USB as an Espressif CDC port; on this PC that is COM9.

| File | Where it runs | Role |
|---|---|---|
| `main.py` | board | Boot program: runs the mode in `mode.txt` (`wifi`, `tag` or `fake`, see below) |
| `tag_flight.py` | board | **Flight mode**: detects the tag on the board, sends its pose to the drone, Wi-Fi off |
| `firmware/` | board | Custom MicroPython with the `tagdet` AprilTag module, and a ready-to-flash image |
| `cam_wifi.py` | board | Hotspot + UDP feed + MJPEG browser preview (bench debugging) |
| `drone_link.py` | board | Pose packets to the drone on UART1 in the `tag_nav/PROTOCOL.md` layout, plus the fake-packet generator |
| `dronecam.py` | PC | UDP receiver (`DroneCam().wait()` gives the newest frame), link tester, `--view` live view with tag readout |
| `tag_view.py` | PC | The page behind `--view`: tag outline, position, jitter, zero button, distance calibration |
| `tagcore_pc.py` | PC | The board's detector on the PC (`firmware/tagcore.dll`) |
| `test_tagcore.py` | PC | Tests the board's detector against ground truth and pupil-apriltags |
| `tilt.py` / `test_tilt.py` | board / PC | Camera position using the drone's IMU tilt, and its test |
| `attitude_rx.py` / `test_attitude_rx.py` | board / PC | Receives the drone's roll/pitch on GPIO41, and its test |
| `make_tag_pdf.py` | PC | Makes the printable tag |
| `tag_pose.py` | PC | pupil-apriltags detection + camera pose in the spec's tag frame + packet encoder; live tool |
| `test_tag_pose.py` | PC | Checks the pose conventions against the spec's sanity checks with rendered tags |
| `tags/` | - | **Print `tag36h11_id0_160mm_letter.pdf`** (US Letter, 100 % scale). OpenCV's generated "tag 0" is a different pattern |
| `cam_usb.py` | board | Pin map + streaming frames over USB (slow, for bench use) |
| `cam_viewer.py` | PC | USB viewer: starts `cam_usb` and shows it at http://localhost:8080 |
| `backup/` | - | Full 8 MB dump of the factory firmware, git-ignored |

PC tools that need pupil-apriltags/OpenCV use the Python 3.13 venv in `camera/.venv`. pupil-apriltags has no Python 3.14 wheel. To rebuild it:
`py -3.13 -m venv .venv` then `.venv/Scripts/python -m pip install pupil-apriltags opencv-python numpy pyserial`.

## Board modes (`mode.txt`)
| Mode | What runs | Wi-Fi |
|---|---|---|
| `wifi` (default) | `cam_wifi`: video streaming for the bench | on (hotspot) |
| `tag` | `tag_flight.run()`: real tag detection, pose packets on UART1 | **off** |
| `fake` | `drone_link.run_fake()`: fake pose packets on UART1 at ~31 Hz for drone-side wiring tests | **off** |

- **Switch modes:** `mpremote connect COM9 exec "f=open('mode.txt','w'); f.write('fake'); f.close()" + reset` (write `wifi` instead to switch back). Close the file: without `f.close()` MicroPython saves an empty file.
- **Rescue:** hold **BOOT** while pressing RESET to force `wifi` mode for that boot.
- **Fake pattern** (20 s cycle): x = 200 sin(2πt/8) mm, y = 150 cos(2πt/8) mm, z = 1000 + 300 sin(2πt/20) mm, yaw = 30° sin(2πt/12), tag 0, quality 100, age 30 ms. The last 2 s of every 10 s send "no tag" (flags 0, pose 0).
- **UART wiring:** board GPIO14 (TX) → drone GPIO18, board GPIO41 (RX) ← drone GPIO17 (roll/pitch), plus a shared GND. 115200 8N1, 3.3 V.
  - These numbers are for the **camera board**. On the drone's own board GPIO41 drives motor M4, so never wire anything to it there.
  - The loopback test ran inside the chip, so the physical pins are untested. Check that the pads are labelled with GPIO numbers before soldering.
  - Packets were checked byte-for-byte against the spec's reference code using the UART's internal loopback.

## Wi-Fi hotspot (default at power-up)
On the PC, join Wi-Fi **`DroneCam-545`** with password **`touchgo545`** (channel 11). This network has no internet access.

- **Watch it:** run `python camera/dronecam.py --view`. It opens http://localhost:8081 with the video, the tag outline and the measured position. Add `--no-tags` for plain video (measured 41.5 fps, no extra packages).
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

- **Mirroring:** this sensor's default image is mirrored, and a mirrored AprilTag can't be detected. Every mode turns on `set_hmirror(True)` to correct it (checked with the printed tag). If you need a 180° turn, change both `hmirror` and `vflip`, never just one.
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
Run `python camera/cam_viewer.py` and add `--size`, `--quality`, `--vflip` or `--hmirror` as needed. It stops the hotspot program; press the board's RESET button (or run `mpremote connect COM9 reset`) to go back to Wi-Fi mode. `--hmirror` flips the normal, correct image.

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

## Tag detection
Tag: **tag36h11, id 0, black square 160 mm**. The board decodes ids 0-9 only.

**Check accuracy with the live view** (`wifi` mode, `python camera/dronecam.py --view`):
1. Calibrate once: face the tag squarely from a tape-measured 60 cm (lens to paper), type the distance, press Calibrate. This writes `calib.json`.
2. Check the height at 40 and 100 cm.
3. Press "Zero here", slide the camera 10 cm along a ruler without tilting it, and read "from zero".

**Speed on the board** (measured 2026-12-07; target is 25 Hz and age under 60 ms):

| Situation | Detection time |
|---|---|
| Plain view, no tag | 6.5 ms (44 fps, age usually 30 ms) |
| Tracking the tag, 0.4 / 0.6 / 1.0 m, busy floor | 19 / 12 / 10 ms |
| Tag lost, searching a very busy floor | 35-75 ms on most scenes (139 ms on the worst test image), so the rate drops to about 7-25 Hz until it is found |

The busy-floor rows are stored test images. Live, printed tag on the floor, hand-held at about 0.95 m: **44 fps, 13-14 ms, age up to 47 ms**. At about 0.4 m, where the tag barely fits in view: 22 ms, 38 fps, age up to 80 ms. (Heights use `calib.json`: focal length 302 px, 43 degrees wide, measured at 60 cm and confirmed at 100 cm.)

**Expected accuracy** (simulated, 160 mm tag, centred and nearly square to the camera, noise and blur added, f = 200 px):

| Height | x/y error, typical / worst 10 % | If the tilt were known from an IMU |
|---|---|---|
| 0.6 m | 6 / 17 mm | under 1 mm |
| 1.0 m | 30 / 80 mm | about 1 mm |

- **In flight the tilt comes from the drone's IMU** (GPIO41, spec v1.1 in `tag_nav/PROTOCOL.md`): `attitude_rx.py` matches it to the moment the tag was exposed and `tilt.py` applies it. If it is over 50 ms old, the tag's tilt is used and flag bit 2 is set. With 0.5 deg of IMU error, `test_tilt.py` gives 7 mm at 0.6 m and 10 mm at 1.0 m.
- Height and yaw are good at both. The x/y error comes from estimating tilt off a small tag, so **hover at about 0.6 m** first.
- The controller should low-pass x/y before differentiating them for velocity.
- Detection is reliable up to 1 m and drops to about 90 % of frames at 1.5 m.
- Below about 0.35 m the tag starts to leave the view.
- **pupil-apriltags is less accurate than the board's detector.** It bundles an older AprilTag library: on a tag squared up with the image its corners are off by up to 0.2 px, against about 0.05 px. The PC tools therefore use the board's code when `firmware/tagcore.dll` is built, and pupil-apriltags otherwise.

## Flashing the tag firmware
Only the app is replaced, so the files on the board stay.
```
mpremote connect COM9 fs cp camera/calib.json :calib.json        (after calibrating)
mpremote connect COM9 bootloader
esptool --chip esp32s3 --port COMx write-flash 0x10000 camera/firmware/touchgo_cam_app.bin
```
`COMx` is the new port that appears in bootloader mode (`mpremote connect list`). Press RESET afterwards, then upload `cam_usb.py`, `drone_link.py`, `attitude_rx.py`, `tilt.py`, `tag_flight.py` and `main.py`.
To go back, write `backup/micropython_camera_api_v0.6.2_stock.bin` at address 0.

## Rebuilding the firmware
`firmware/build.ps1` (Windows, ESP-IDF 5.5.2) expects these in `C:/esp/touchgo`:
- `micropython` v1.27.0 + `firmware/micropython-windows.patch` (with the `micropython-lib` and `berkeley-db-1.xx` submodules)
- `micropython-camera-API` v0.6.2 (with submodules) and `mp_jpeg` (7215ab1)
- `apriltag` v3.4.5 + `firmware/apriltag-esp32.patch` (hot loops in single precision)
- `mpycross`: `pip install --target C:/esp/touchgo/mpycross mpy-cross==1.27.0.post2`

`sh firmware/build_host.sh` builds the same detector for the PC.
