# tilt.py: camera position from the tag's place in the picture + the drone's IMU tilt.
# Pure math, runs on the board (MicroPython) and on the PC (test_tilt.py).
#
# The detector measures t (tag centre in camera coordinates) to about 1 mm, but the tilt it
# reads off a small tag is noisy. The IMU's tilt replaces that. Assumes the tag lies level and
# the top of the image points to the drone's nose.
import math


def level_pose(t, yaw_deg, roll_deg, pitch_deg):
    """t = (right, down, forward) of the tag centre in the image, mm. yaw = tag +Y to image up, CCW.
    roll + = right side down, pitch + = nose down (flight_con's convention).
    Returns the camera's x, y, z in the tag frame, mm."""
    # straight down, in camera axes
    dx, dy, dz = math.tan(math.radians(roll_deg)), -math.tan(math.radians(pitch_deg)), 1.0
    n = math.sqrt(dx * dx + dy * dy + 1)
    dx, dy, dz = dx / n, dy / n, dz / n
    # level forward = image up (0, -1, 0) without its vertical part; level right = forward x up
    fx, fy, fz = dy * dx, dy * dy - 1, dy * dz
    n = math.sqrt(fx * fx + fy * fy + fz * fz)
    fx, fy, fz = fx / n, fy / n, fz / n
    rx, ry, rz = dy * fz - dz * fy, dz * fx - dx * fz, dx * fy - dy * fx
    fwd = t[0] * fx + t[1] * fy + t[2] * fz  # tag relative to the camera, level axes
    right = t[0] * rx + t[1] * ry + t[2] * rz
    z = t[0] * dx + t[1] * dy + t[2] * dz
    s, c = math.sin(math.radians(yaw_deg)), math.cos(math.radians(yaw_deg))
    return fwd * s - right * c, -fwd * c - right * s, z
