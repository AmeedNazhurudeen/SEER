"""One human-readable status line per second on /seer/status."""
import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from seer_msgs.msg import AutopilotState, ModuleList, SystemAlert, VehicleState
from seer_robot.nodes.util import run


class Status(Node):
    def __init__(self):
        super().__init__("status")
        self.v, self.a, self.m, self.al, self.src = "no state", "off", "none", "-", "-"
        self.create_subscription(VehicleState, "/seer/state", lambda m: setattr(self, "v", f"{'ARMED' if m.armed else 'DISARMED'} ({m.reason})"), 10)
        self.create_subscription(AutopilotState, "/seer/autopilot/state", lambda m: setattr(self, "a", f"{m.mode} leg {m.leg}/{m.legs}{' BLOCKED' if m.blocked else ''}"), 10)
        self.create_subscription(ModuleList, "/seer/modules", lambda m: setattr(self, "m", ", ".join(c.key for c in m.modules) or "none"), 10)
        self.create_subscription(SystemAlert, "/seer/alerts", lambda m: setattr(self, "al", f"{m.level}: {m.message}"), 10)
        self.create_subscription(String, "/seer/cmd_source", lambda m: setattr(self, "src", m.data), 10)
        self.p = self.create_publisher(String, "/seer/status", 10); self.create_timer(1.0, self.tick)

    def tick(self):
        s = f"vehicle: {self.v} | control: {self.src} | autopilot: {self.a} | modules: {self.m} | last alert: {self.al}"; self.p.publish(String(data=s)); self.get_logger().info(s)


def main(): run(Status)
