# main.py: boot program for the ESP32-S3-CAM. Picks a mode from mode.txt on the board:
#
#   tag  : FLIGHT. Wi-Fi OFF, detects the AprilTag on the board and sends its pose to the
#          drone on UART1 (tag_flight.py). Needs the firmware from camera/firmware.
#   wifi : hotspot + video stream for bench debugging (cam_wifi.py). Default.
#   fake : Wi-Fi OFF, fake pose packets to the drone on UART1 (drone_link.py),
#          so the drone side can test wiring/parsing before detection is done.
#
# Set it with:  mpremote connect COM9 exec "f=open('mode.txt','w'); f.write('fake'); f.close()" + reset
# Hold the BOOT button while powering up / pressing RESET to force 'wifi' (rescue).
# Ctrl-C over USB (mpremote) stops whatever is running and gives back the REPL.
import time
from machine import Pin

time.sleep(1)  # window to Ctrl-C before anything starts


def read_mode():
    if Pin(0, Pin.IN, Pin.PULL_UP).value() == 0:  # BOOT held
        return "wifi"
    try:
        with open("mode.txt") as f:
            return f.read().strip() or "wifi"
    except OSError:
        return "wifi"


mode = read_mode()
print("main.py: mode =", mode)
try:
    if mode == "fake":
        import drone_link
        drone_link.run_fake()
    elif mode == "tag":
        import tag_flight
        tag_flight.run()
    else:
        import cam_wifi
        cam_wifi.run()
except KeyboardInterrupt:
    print("stopped")
except Exception as e:  # never brick the REPL
    import sys
    sys.print_exception(e)
