"""Writes alerts, vehicle state changes, module changes, autopilot mode changes and command-source changes to a JSON-lines file.
Directory: parameter log_dir, else $SEER_LOG_DIR, else ./seer_logs."""
import json, os, time
import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from seer_msgs.msg import AutopilotState, ModuleList, SystemAlert, VehicleState
from seer_robot.nodes.util import seconds, run


class Logger(Node):
    def __init__(self):
        super().__init__("data_logger")
        self.declare_parameter("log_dir", os.environ.get("SEER_LOG_DIR", "seer_logs")); d = self.get_parameter("log_dir").value; os.makedirs(d, exist_ok=True)
        self.path = os.path.join(d, time.strftime("seer_%Y%m%d_%H%M%S.jsonl")); self.f = open(self.path, "a", buffering=1); self.last = {}
        self.create_subscription(SystemAlert, "/seer/alerts", lambda m: self.w("alert", alert_kind=m.kind, level=m.level, message=m.message), 10)
        self.create_subscription(VehicleState, "/seer/state", lambda m: self.change("state", (m.armed, m.reason, m.leak), armed=m.armed, reason=m.reason, leak=m.leak), 10)
        self.create_subscription(AutopilotState, "/seer/autopilot/state", lambda m: self.change("autopilot", (m.mode, m.leg), mode=m.mode, leg=m.leg, legs=m.legs), 10)
        self.create_subscription(String, "/seer/cmd_source", lambda m: self.change("cmd_source", m.data, source=m.data), 10)
        self.create_subscription(ModuleList, "/seer/modules", lambda m: self.change("modules", tuple(c.key for c in m.modules), keys=[c.key for c in m.modules], rejected=list(m.rejected)), 10)
        self.get_logger().info(f"logging to {self.path}")

    def w(self, kind, **kw): self.f.write(json.dumps({"t": round(seconds(self), 3), "kind": kind, **kw}) + "\n")

    def change(self, kind, key, **kw):                                                # log changes only, not every sample
        if self.last.get(kind) != key: self.last[kind] = key; self.w(kind, **kw)


def main(): run(Logger)
