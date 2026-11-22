# flight_con/safety.py - arming state machine and failsafes.
#
#   DISARMED --(Y button, sticks/tilt/battery OK, BENCH off)--> ARMED
#   ARMED    --(A button | link lost | battery low)-----------> LANDING
#   LANDING  --(throttle ramped to 0)------------------------> DISARMED
#   any      --(X button | tilt > MAX_TILT_KILL | IMU fault)-> DISARMED (motors cut)
import config as C

DISARMED, ARMED, LANDING = 0, 1, 2
STATE_NAMES = ("DISARMED", "ARMED", "LANDING")


class Safety:
    def __init__(self):
        self.state = DISARMED
        self.reason = "boot"
        self._bat_low_t = None
        self._land_thr = 0.0

    def kill(self, reason):
        self.state = DISARMED
        self.reason = reason

    def request_arm(self, thr_stick, roll, pitch, bat_v, link_ok):
        if C.BENCH:
            return self._refuse("BENCH mode (config.BENCH)")
        if self.state != DISARMED:
            return self._refuse("already armed")
        if thr_stick > 0:
            return self._refuse("throttle not at zero")
        if abs(roll) > C.ARM_MAX_TILT or abs(pitch) > C.ARM_MAX_TILT:
            return self._refuse("not level")
        if bat_v < C.BAT_LOW_V:
            return self._refuse("battery low")
        if not link_ok:
            return self._refuse("no link")
        self.state = ARMED
        self.reason = "armed"
        return True

    def _refuse(self, why):
        self.reason = "arm refused: " + why
        return False

    def land(self, reason, current_thr):
        if self.state == ARMED:
            self.state = LANDING
            self.reason = reason
            self._land_thr = current_thr

    def check(self, roll, pitch, link_age_s, bat_v, now_s, current_thr):
        """Run every loop iteration while not DISARMED."""
        if self.state == DISARMED:
            return
        if abs(roll) > C.MAX_TILT_KILL or abs(pitch) > C.MAX_TILT_KILL:
            self.kill("tilt %.0f/%.0f deg" % (roll, pitch))
            return
        if link_age_s > C.LINK_TIMEOUT_S:
            self.land("link lost", current_thr)
        if bat_v < C.BAT_LOW_V:
            if self._bat_low_t is None:
                self._bat_low_t = now_s
            elif now_s - self._bat_low_t > C.BAT_LOW_S:
                self.land("battery low", current_thr)
        else:
            self._bat_low_t = None

    def throttle(self, stick_thr, dt):
        """Throttle actually allowed this iteration (0..THR_LIMIT)."""
        if self.state == ARMED:
            return stick_thr
        if self.state == LANDING:
            self._land_thr -= C.LAND_RAMP_PER_S * dt
            if self._land_thr <= C.THR_FLYING:
                self.kill("landed (" + self.reason + ")")
                return 0.0
            return self._land_thr
        return 0.0
