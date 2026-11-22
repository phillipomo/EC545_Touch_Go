# flight_con/attitude.py - complementary filter: gyro for speed, accel for drift-free level.
import math

_RAD2DEG = 57.29578


def accel_angles(aF, aR, aU):
    """Tilt from gravity alone. roll + = right side down, pitch + = nose down."""
    roll = math.atan2(-aR, aU) * _RAD2DEG
    pitch = math.atan2(-aF, math.sqrt(aR * aR + aU * aU)) * _RAD2DEG
    return roll, pitch


class Attitude:
    def __init__(self, alpha, g_ref=1.0):
        self.alpha = alpha
        self.g_ref = g_ref          # |accel| at rest (this chip reads ~0.9 g)
        self.roll = 0.0
        self.pitch = 0.0
        self.yaw = 0.0              # gyro-integrated only: drifts slowly
        self.roll_off = 0.0
        self.pitch_off = 0.0

    def level(self, acc):
        """Call at boot with the drone on a level surface: that becomes 0/0."""
        r, p = accel_angles(*acc)
        self.roll_off, self.pitch_off = r, p
        self.roll = self.pitch = self.yaw = 0.0
        self.g_ref = math.sqrt(acc[0] ** 2 + acc[1] ** 2 + acc[2] ** 2)

    def update(self, acc, gyr, dt):
        a = self.alpha
        self.roll += gyr[0] * dt
        self.pitch += gyr[1] * dt
        self.yaw += gyr[2] * dt
        if self.yaw > 180.0:
            self.yaw -= 360.0
        elif self.yaw < -180.0:
            self.yaw += 360.0
        # trust the accelerometer only when it measures ~gravity (not during hard manoeuvres)
        mag = math.sqrt(acc[0] * acc[0] + acc[1] * acc[1] + acc[2] * acc[2])
        if 0.75 * self.g_ref < mag < 1.25 * self.g_ref:
            r, p = accel_angles(*acc)
            self.roll = a * self.roll + (1.0 - a) * (r - self.roll_off)
            self.pitch = a * self.pitch + (1.0 - a) * (p - self.pitch_off)
