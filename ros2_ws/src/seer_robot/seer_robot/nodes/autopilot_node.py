"""Autopilot: depth + heading hold, timed-leg mission, sonar obstacle limit. Output /seer/cmd_vel_auto (only while hold/mission is active).
Services: /seer/autopilot/hold (SetBool), /seer/mission/start (Trigger), /seer/mission/stop (Trigger). Param `legs` = flat [heading_deg, depth_m, duration_s, surge, ...].
Autonomy must also be enabled in teleop (/seer/autonomy) for the commands to reach the thrusters."""
import math
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from sensor_msgs.msg import Imu, Range
from std_msgs.msg import Float32
from std_srvs.srv import SetBool, Trigger
from seer_msgs.msg import AutopilotState, SystemAlert
from seer_robot.autopilot import Autopilot
from seer_robot.nodes.util import header, run, yaw_from_quat


class Pilot(Node):
    def __init__(self):
        super().__init__("autopilot")
        self.declare_parameter("legs", [0.0, 1.5, 5.0, 0.5, 90.0, 1.5, 4.0, 0.5])
        self.declare_parameter("warn_m", 1.5); self.declare_parameter("stop_m", 0.7)
        self.ap = Autopilot(warn=self.get_parameter("warn_m").value, stop=self.get_parameter("stop_m").value)
        self.yaw, self.depth, self.rng, self.was_blocked, self.n = 0.0, 0.0, None, False, 0
        self.create_subscription(Imu, "/seer/imu", lambda m: setattr(self, "yaw", yaw_from_quat(m.orientation)), 10)
        self.create_subscription(Float32, "/seer/depth", lambda m: setattr(self, "depth", m.data), 10)
        self.create_subscription(Range, "/seer/sonar", lambda m: setattr(self, "rng", m.range), 10)
        self.create_service(SetBool, "/seer/autopilot/hold", self.on_hold); self.create_service(Trigger, "/seer/mission/start", self.on_start)
        self.create_service(Trigger, "/seer/mission/stop", self.on_stop)
        self.p, self.p_state = self.create_publisher(Twist, "/seer/cmd_vel_auto", 10), self.create_publisher(AutopilotState, "/seer/autopilot/state", 10)
        self.p_alert = self.create_publisher(SystemAlert, "/seer/alerts", 10)
        self.create_timer(0.05, self.tick)

    def on_hold(self, req, res):
        if req.data: self.ap.engage_hold(self.yaw, self.depth); res.message = f"holding depth {self.depth:.2f} m, heading {math.degrees(self.yaw):.0f} deg"
        else: self.ap.off(); res.message = "hold off"
        res.success = True; return res

    def on_start(self, req, res):
        w = list(self.get_parameter("legs").value); legs = [tuple(w[i:i + 4]) for i in range(0, len(w) - len(w) % 4, 4)]
        self.ap.start_mission(legs); res.success, res.message = bool(legs), f"mission started: {len(legs)} legs"; return res

    def on_stop(self, req, res): self.ap.off(); res.success, res.message = True, "autopilot off"; return res

    def tick(self):
        cmd, info = self.ap.update(self.yaw, self.depth, self.rng, 0.05); self.n += 1
        if info["mode"] in ("hold", "mission"):
            t = Twist(); t.linear.x, t.linear.y, t.linear.z, t.angular.x, t.angular.z = (cmd[k] for k in ("surge", "sway", "heave", "roll", "yaw")); self.p.publish(t)
        if info["blocked"] != self.was_blocked:
            self.was_blocked = info["blocked"]; a = SystemAlert(); a.header = header(self, "sonar_link"); a.kind = "obstacle"
            a.level = "critical" if info["blocked"] else "info"; a.message = f"forward path {'BLOCKED' if info['blocked'] else 'clear'} (sonar {self.rng})"; self.p_alert.publish(a)
        if self.n % 4 == 0:
            s = AutopilotState(); s.header = header(self, "base_link"); s.mode, s.leg, s.legs = info["mode"], info["leg"], info["legs"]
            s.depth_target, s.yaw_target_deg, s.blocked, s.speed_limit = float(info["depth_target"]), float(info["yaw_target_deg"]), info["blocked"], float(info["limit"]); self.p_state.publish(s)


def main(): run(Pilot)
