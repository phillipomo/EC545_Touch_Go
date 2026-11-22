# flight_con/imu.py - QMI8658A 6-axis IMU driver (accel + gyro over I2C).
import struct
import time

import config as C

_WHO_AM_I = 0x00
_CTRL1, _CTRL2, _CTRL3, _CTRL5, _CTRL7 = 0x02, 0x03, 0x04, 0x06, 0x08
_AX_L = 0x35                    # AX,AY,AZ,GX,GY,GZ: 12 bytes, little endian
_RESET = 0x60

ACC_LSB = 4096.0                # LSB per g   at +-8 g
GYR_LSB = 32.0                  # LSB per dps at +-1024 dps


class IMU:
    def __init__(self, i2c, addr=C.IMU_ADDR):
        self.i2c = i2c
        self.addr = addr
        # Retry: right after boot the stock firmware may still be mid-transaction on
        # this bus when mpremote interrupts it, so one bad read is not fatal.
        who = None
        for _ in range(10):
            try:
                who = i2c.readfrom_mem(addr, _WHO_AM_I, 1)[0]
                if who == 0x05:
                    break
            except OSError:
                pass
            time.sleep_ms(20)
        if who != 0x05:
            raise OSError("QMI8658A not found at %#x (WHO_AM_I=%s)" % (addr, who))
        self._w(_RESET, 0xB0)
        time.sleep_ms(20)
        self._w(_CTRL1, 0x40)   # register auto-increment, little endian
        self._w(_CTRL2, 0x23)   # accel +-8 g, 1 kHz
        self._w(_CTRL3, 0x63)   # gyro +-1024 dps, 1 kHz
        self._w(_CTRL5, C.IMU_CTRL5)  # accel + gyro low-pass filters (see config)
        self._w(_CTRL7, 0x03)   # enable accel + gyro
        time.sleep_ms(50)
        self.buf = bytearray(12)
        self.gbias = [0.0, 0.0, 0.0]    # raw gyro offsets (LSB), from calibrate()
        # axis mapping from config: (index, sign)
        self._af, self._ar, self._au = C.ACC_F, C.ACC_R, C.ACC_U
        self._gr, self._gp, self._gy = C.GYR_ROLL, C.GYR_PITCH, C.GYR_YAW

    def _w(self, reg, val):
        self.i2c.writeto_mem(self.addr, reg, bytes([val]))

    def read_raw(self):
        """Unmapped raw sensor counts: (ax, ay, az, gx, gy, gz)."""
        self.i2c.readfrom_mem_into(self.addr, _AX_L, self.buf)
        return struct.unpack("<6h", self.buf)

    def calibrate(self, n=500, max_spread_dps=12.0, tries=5, blink=None):
        """Average the gyro while the drone sits still. Retries if it moved.
        Returns the mean raw accel (ax, ay, az) in g, or raises if never still."""
        for _ in range(tries):
            sg = [0.0, 0.0, 0.0]
            sa = [0.0, 0.0, 0.0]
            lo = [1e9] * 3
            hi = [-1e9] * 3
            for i in range(n):
                v = self.read_raw()
                for k in range(3):
                    sa[k] += v[k]
                    g = v[3 + k]
                    sg[k] += g
                    lo[k] = min(lo[k], g)
                    hi[k] = max(hi[k], g)
                if blink and i % 50 == 0:
                    blink()
                time.sleep_ms(2)
            # peak-to-peak gyro over the window: noise is a few dps, a nudge is much more
            spread = max((hi[k] - lo[k]) / GYR_LSB for k in range(3))
            if spread <= max_spread_dps:
                self.gbias = [s / n for s in sg]
                return tuple(s / n / ACC_LSB for s in sa)
        raise OSError("IMU calibration failed: drone kept moving")

    def read(self):
        """-> (aF, aR, aU) in g and (roll_rate, pitch_rate, yaw_rate) in deg/s,
        mapped to the body frame, gyro bias removed."""
        v = self.read_raw()
        b = self.gbias
        af, ar, au = self._af, self._ar, self._au
        gr, gp, gy = self._gr, self._gp, self._gy
        acc = (af[1] * v[af[0]] / ACC_LSB,
               ar[1] * v[ar[0]] / ACC_LSB,
               au[1] * v[au[0]] / ACC_LSB)
        gyr = (gr[1] * (v[3 + gr[0]] - b[gr[0]]) / GYR_LSB,
               gp[1] * (v[3 + gp[0]] - b[gp[0]]) / GYR_LSB,
               gy[1] * (v[3 + gy[0]] - b[gy[0]]) / GYR_LSB)
        return acc, gyr
