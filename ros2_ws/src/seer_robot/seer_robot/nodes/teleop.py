"""Operator/autonomy arbitration. Inputs /seer/cmd_vel_manual and /seer/cmd_vel_auto; output /seer/cmd_vel (20 Hz) and /seer/cmd_source.
Manual input always wins. Autonomy is off until /seer/autonomy is set true."""
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import String
from std_srvs.srv import SetBool
from seer_robot.arbiter import arbitrate
from seer_robot.nodes.util import seconds, run


def axes(t): return dict(surge=t.linear.x, sway=t.linear.y, heave=t.linear.z, yaw=t.angular.z, roll=t.angular.x)


class Teleop(Node):
    def __init__(self):
        super().__init__("teleop")
        self.m = self.a = self.mt = self.at = None; self.auto_on = False
        self.create_subscription(Twist, "/seer/cmd_vel_manual", lambda m: (setattr(self, "m", axes(m)), setattr(self, "mt", seconds(self))), 10)
        self.create_subscription(Twist, "/seer/cmd_vel_auto", lambda m: (setattr(self, "a", axes(m)), setattr(self, "at", seconds(self))), 10)
        self.create_service(SetBool, "/seer/autonomy", self.on_auto)
        self.p, self.p_src = self.create_publisher(Twist, "/seer/cmd_vel", 10), self.create_publisher(String, "/seer/cmd_source", 10)
        self.create_timer(0.05, self.tick)

    def on_auto(self, req, res):
        self.auto_on, res.success, res.message = req.data, True, f"autonomy {'enabled' if req.data else 'disabled'}"; return res

    def tick(self):
        n = seconds(self)
        c, src = arbitrate(self.m, self.a, None if self.mt is None else n - self.mt, None if self.at is None else n - self.at, self.auto_on)
        t = Twist(); t.linear.x, t.linear.y, t.linear.z, t.angular.x, t.angular.z = (c[k] for k in ("surge", "sway", "heave", "roll", "yaw"))
        self.p.publish(t); self.p_src.publish(String(data=src))


def main(): run(Teleop)
