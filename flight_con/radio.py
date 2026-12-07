
# flight_con/radio.py - BLE link, same protocol the laptop scripts already speak.
#
# In : 8-byte controller packet [1, LX=rol, LY=pit, RX=yaw, RY=thr, BTN, 0, 6]
#      stick bytes decoded exactly like the stock main.py (101..154 = 0).
#      Buttons: 24 (Y) = ARM, 72 (A) = LAND, 136 (X) = KILL.
#      thr here is ABSOLUTE throttle: <= 0 -> 0 %, 1..100 -> 1..100 % (x THR_LIMIT).
# Out: big-endian uint16 fields, value + 32768 (laptop decode() unchanged):
#      0-2 roll/pitch/yaw x100, 3-6 sticks, 7 battery (10 mV), 8 altitude cm (0: no baro yet),
#      9-12 motor outputs (permille), 13 state, 14 loop Hz,
#      15-17 gyro roll/pitch/yaw rate (deg/s x10)
import struct
import time

import bluetooth
import ble_simple_peripheral

BTN_ARM, BTN_LAND, BTN_KILL = 24, 72, 136


def _axis(b):
    if 100 < b < 155:
        return 0
    return b - 100 if b <= 100 else b - 155


class Radio:
    def __init__(self, name):
        ble = bluetooth.BLE()
        ble.active(True)
        try:
            ble.config(mtu=64)          # 18 telemetry fields = 36 bytes > default 20
        except Exception:
            pass
        self.p = ble_simple_peripheral.BLESimplePeripheral(ble, name=name)
        self.p.on_write(self._rx)
        self.pkt = None
        self.t_rx = None
        self.buttons = []
        self.short_telemetry = False

    def _rx(self, data):                # runs in the BLE callback: keep it tiny
        if len(data) >= 6:
            self.pkt = bytes(data)
            self.t_rx = time.ticks_ms()
            if data[5] in (BTN_ARM, BTN_LAND, BTN_KILL):
                self.buttons.append(data[5])

    def pop_buttons(self):
        if not self.buttons:
            return ()
        b, self.buttons = self.buttons, []
        return b

    def sticks(self):
        """-> (rol, pit, yaw, thr) each -100..100; zeros if nothing received yet."""
        p = self.pkt
        if p is None:
            return 0, 0, 0, 0
        return _axis(p[1]), _axis(p[2]), _axis(p[3]), _axis(p[4])

    def link_age_s(self):
        if self.t_rx is None:
            return 1e9
        return time.ticks_diff(time.ticks_ms(), self.t_rx) / 1000.0

    def connected(self):
        return self.p.is_connected()

    def send(self, fields):
        if not self.p.is_connected():
            return
        vals = [max(0, min(65535, int(v) + 32768)) for v in fields]
        if self.short_telemetry:
            vals = vals[:9]
        try:
            self.p.send(struct.pack(">%dH" % len(vals), *vals))
        except Exception:
            # MTU too small for the extended packet: fall back to the stock 18 bytes
            self.short_telemetry = True

    def send_tag(self, pkt):
        """Forward one camera tag packet (20 bytes, built by tagport.ble_pack).
        Separate from send(): a failure here must never switch telemetry to short mode."""
        if not self.p.is_connected():
            return False
        try:
            self.p.send(pkt)
            return True
        except Exception:
            self.tag_send_errors = getattr(self, "tag_send_errors", 0) + 1
            return False
