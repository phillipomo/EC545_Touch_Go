# tag_nav/drone/tagport.py - camera board <-> drone UART link (MicroPython on the drone).
#
# camera -> drone: tag pose packets (below). drone -> camera: the drone's IMU roll/pitch at
# ~125 Hz (ATT_* below), which the camera uses instead of the tilt it would get from the tag.
#
# The camera board sends one 23-byte packet per processed frame (tag_nav/PROTOCOL.md):
#   AA 55 | ver u8 | flags u8 | seq u16 | age_ms u16 | tag_id u8 | quality u8 |
#   x_mm y_mm z_mm yaw_cdeg | 2 x i16 reserved (send 0) | checksum u8
#   little-endian, checksum = sum(bytes 2..21) & 0xFF
#
# Parser is plain Python (no machine import at module level), so the laptop tests and
# tag_compare.py import the same code that runs on the drone.
#
# Upload:  mpremote fs cp tag_nav/drone/tagport.py :tagport.py
# Enable:  flight_con/config.py  TAG_UART = True
import struct

SYNC0, SYNC1 = 0xAA, 0x55
VERSION = 1
PKT_LEN = 23
BODY_FMT = "<BBHHBBhhhhhh"          # bytes 2..21 (20 bytes)
FLAG_VALID = 0x01                   # tag found and pose valid
FLAG_MULTI = 0x02                   # more than one tag in view
FLAG_TAG_TILT = 0x04                # fallback: tilt taken from the tag (no fresh drone attitude)

# drone -> camera attitude (the drone's IMU tilt, which the camera uses in place of the tag's):
#   AA 57 | seq u8 | t_ms u16 (drone clock, wraps) | roll_cdeg i16 | pitch_cdeg i16 | checksum u8
#   10 bytes, little-endian, checksum = sum(bytes 2..8) & 0xFF.
#   roll + = right side down, pitch + = nose down (drone body frame; level = the surface it booted on)
ATT_SYNC1 = 0x57
ATT_LEN = 10
ATT_FMT = "<BHhh"                   # bytes 2..8

# forwarded to the laptop as its own BLE notification (20 bytes, telemetry is 18 or 36):
#   'T' | flags u8 | seq u16 | age_ms u16 | tag_id u8 | quality u8 |
#   x_mm y_mm z_mm yaw_cdeg roll_cdeg pitch_cdeg (i16 each), little-endian
BLE_MARK = 0x54
BLE_FMT = "<BBHHBBhhhhhh"
BLE_LEN = 20
# delay the drone adds before forwarding: 23 bytes on the wire at 115200 (~2 ms)
# + up to one 4 ms control loop before poll() sees them
DRONE_DELAY_MS = 4


def checksum(b, start):
    s = 0
    for i in range(start + 2, start + 22):
        s += b[i]
    return s & 0xFF


def pack(seq, age_ms, flags, tag_id, quality, x, y, z, yaw, roll=0, pitch=0):
    """Camera-side packet builder (same as PROTOCOL.md), used by tests and the test sender."""
    body = struct.pack(BODY_FMT, VERSION, flags, seq & 0xFFFF, max(0, min(65535, age_ms)),
                       tag_id & 0xFF, max(0, min(255, quality)), x, y, z, yaw, roll, pitch)
    return bytes((SYNC0, SYNC1)) + body + bytes((sum(body) & 0xFF,))


class Parser:
    """Feed raw UART bytes, get decoded packets. Resyncs after garbage or a bad checksum.
    Packet tuple: (flags, seq, age_ms, tag_id, quality, x, y, z, yaw, roll, pitch)."""

    MAX_BUF = 128

    def __init__(self):
        self.buf = b""
        self.good = 0
        self.bad = 0            # sync found but checksum / version wrong
        self.skipped = 0        # bytes thrown away while hunting for sync

    def feed(self, data):
        b = self.buf + data if self.buf else data
        out = []
        i = 0
        n = len(b)
        while n - i >= PKT_LEN:
            if b[i] != SYNC0 or b[i + 1] != SYNC1:
                i += 1
                self.skipped += 1
                continue
            if b[i + 2] != VERSION or checksum(b, i) != b[i + 22]:
                self.bad += 1
                i += 1
                continue
            v = struct.unpack_from(BODY_FMT, b, i + 2)
            out.append(v[1:])
            self.good += 1
            i += PKT_LEN
        rest = b[i:]
        if len(rest) > self.MAX_BUF:            # can't happen with n - i < PKT_LEN, belt and braces
            rest = rest[-PKT_LEN:]
        self.buf = bytes(rest)
        return out


def att_pack_into(buf, seq, t_ms, roll_deg, pitch_deg):
    """Fill a 10-byte bytearray with one attitude packet (no allocation: runs at 125 Hz)."""
    buf[0], buf[1] = SYNC0, ATT_SYNC1
    struct.pack_into(ATT_FMT, buf, 2, seq & 0xFF, t_ms & 0xFFFF,
                     max(-18000, min(18000, int(roll_deg * 100))),
                     max(-18000, min(18000, int(pitch_deg * 100))))
    s = 0
    for i in range(2, 9):
        s += buf[i]
    buf[9] = s & 0xFF
    return buf


def att_unpack(b, i=0):
    """Reference decoder (camera side / tests). -> (seq, t_ms, roll_deg, pitch_deg) or None."""
    if len(b) - i < ATT_LEN or b[i] != SYNC0 or b[i + 1] != ATT_SYNC1:
        return None
    if sum(b[i + 2:i + 9]) & 0xFF != b[i + 9]:
        return None
    seq, t_ms, r, p = struct.unpack_from(ATT_FMT, b, i + 2)
    return seq, t_ms, r / 100.0, p / 100.0


def ble_pack(p, extra_age_ms=DRONE_DELAY_MS):
    flags, seq, age, tag_id, q, x, y, z, yaw, roll, pitch = p
    return struct.pack(BLE_FMT, BLE_MARK, flags, seq, min(65535, age + extra_age_ms),
                       tag_id, q, x, y, z, yaw, roll, pitch)


def ble_unpack(pkt):
    """Laptop side. -> (flags, seq, age_ms, tag_id, quality, x, y, z, yaw, roll, pitch) or None."""
    if len(pkt) != BLE_LEN or pkt[0] != BLE_MARK:
        return None
    return struct.unpack(BLE_FMT, pkt)[1:]


class TagPort:
    """Non-blocking UART reader for the flight loop. poll() costs ~0.1 ms when idle."""

    def __init__(self, uart_id, tx, rx, baud):
        from machine import UART            # drone only
        self.uart = UART(uart_id, baudrate=baud, tx=tx, rx=rx, rxbuf=512, txbuf=256)
        self.parser = Parser()
        self.latest = None
        self.att_buf = bytearray(ATT_LEN)
        self.att_seq = 0

    def send_attitude(self, roll_deg, pitch_deg, t_ms):
        """Queue one attitude packet for the camera. uart.write only copies into the TX buffer
        (10 bytes; at 125 Hz the line is ~11 % busy), so it does not stall the loop."""
        att_pack_into(self.att_buf, self.att_seq, t_ms, roll_deg, pitch_deg)
        self.att_seq = (self.att_seq + 1) & 0xFF
        self.uart.write(self.att_buf)

    def poll(self):
        """Read whatever has arrived. Returns the newest complete packet, or None."""
        n = self.uart.any()
        if not n:
            return None
        data = self.uart.read(min(n, 256))
        if not data:
            return None
        pkts = self.parser.feed(data)
        if not pkts:
            return None
        self.latest = pkts[-1]                  # several at once (loop stalled): newest wins
        return self.latest
