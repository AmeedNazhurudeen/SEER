"""SEER autopilot logic: depth hold + yaw (heading) hold, a mission of timed legs, and a forward-sonar obstacle limit.
SEER has no position sensor (no DVL, no GPS), so there are NO position waypoints: a leg is (heading, depth, duration, surge), which is what
an IMU + depth sensor + sonar vehicle can honestly do. Axes use the mixer's frame: yaw + = counter-clockwise, heave + = up, depth + = down."""
import math
from .dynamics import wrap


def clamp(x, lo, hi):
    return max(lo, min(hi, x))


def speed_limit(range_m, warn=1.5, stop=0.7):
    """0 at or below `stop`, 1 at or above `warn`, linear between; None (no sonar) = no limit."""
    return 1.0 if range_m is None else clamp((range_m - stop) / (warn - stop), 0.0, 1.0)


class Autopilot:
    def __init__(self, legs=(), kz=0.8, kyaw=1.2, heave_max=0.5, yaw_max=0.6, turn_tol_deg=12.0, warn=1.5, stop=0.7):
        self.legs = [tuple(map(float, l)) for l in legs]
        self.kz, self.kyaw, self.heave_max, self.yaw_max = kz, kyaw, heave_max, yaw_max
        self.turn_tol, self.warn, self.stop = math.radians(turn_tol_deg), warn, stop
        self.mode, self.leg, self.leg_t = "off", 0, 0.0
        self.t_depth, self.t_yaw, self.blocked, self.limit = 0.0, 0.0, False, 1.0
        self._turning = True

    def off(self):
        self.mode = "off"

    def engage_hold(self, yaw, depth):
        self.t_yaw, self.t_depth, self.mode, self.blocked = yaw, depth, "hold", False

    def start_mission(self, legs=None):
        if legs is not None: self.legs = [tuple(map(float, l)) for l in legs]
        self.leg, self.leg_t, self._turning = 0, 0.0, True
        self.mode = "mission" if self.legs else "done"

    def update(self, yaw, depth, range_m, dt):
        """Returns (cmd dict surge/sway/heave/yaw/roll, info dict)."""
        cmd = dict(surge=0.0, sway=0.0, heave=0.0, yaw=0.0, roll=0.0)
        self.limit = speed_limit(range_m, self.warn, self.stop)
        if self.mode in ("off", "done"):
            return cmd, self._info()
        if self.mode == "mission":
            heading, self.t_depth, duration, surge = self.legs[self.leg]
            self.t_yaw = math.radians(heading)
        err = wrap(self.t_yaw - yaw)
        cmd["heave"] = clamp(self.kz * (depth - self.t_depth), -self.heave_max, self.heave_max)
        cmd["yaw"] = clamp(self.kyaw * err, -self.yaw_max, self.yaw_max)
        if self.mode == "mission":
            tol = self.turn_tol if self._turning else 2 * self.turn_tol          # hysteresis so it does not chatter at the boundary
            self._turning = abs(err) > tol
            # the limit shrinks in proportion to the remaining distance, so the vehicle reaches the stop distance only asymptotically:
            # call it blocked once the allowed speed is under 5 %
            self.blocked = (not self._turning) and surge > 0 and self.limit < 0.05
            if not self._turning:
                cmd["surge"] = surge * self.limit
                if not self.blocked: self.leg_t += dt                             # the leg clock pauses while blocked
            if self.leg_t >= duration:
                self.leg, self.leg_t, self._turning = self.leg + 1, 0.0, True
                if self.leg >= len(self.legs):
                    self.mode = "done"; cmd = dict(surge=0.0, sway=0.0, heave=cmd["heave"], yaw=0.0, roll=0.0)
        return cmd, self._info()

    def _info(self):
        return dict(mode=self.mode, leg=self.leg, legs=len(self.legs), depth_target=self.t_depth, yaw_target_deg=math.degrees(self.t_yaw),
                    blocked=self.blocked, limit=self.limit)
