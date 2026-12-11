"""Flight-controller stand-in (what ArduSub does): arming rules, link watchdog, latched leak cut-off, thruster mixing.
Subscribes /seer/cmd_vel, /seer/leak. Publishes /seer/esc and /seer/state. Service /seer/arm.
Not used when the real ArduSub is connected through ardusub_link."""
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import Bool
from std_srvs.srv import SetBool
from seer_msgs.msg import ThrusterPWM, VehicleState
from seer_robot import mixer
from seer_robot.safety import Safety
from seer_robot.nodes.util import header, seconds, run


class FcSim(Node):
    def __init__(self):
        super().__init__("fc_sim")
        self.s, self.axes, self.cmd_t = Safety(), dict(surge=0., sway=0., heave=0., yaw=0., roll=0.), None
        self.create_subscription(Twist, "/seer/cmd_vel", self.on_cmd, 10)
        self.create_subscription(Bool, "/seer/leak", lambda m: self.s.set_leak(m.data), 10)
        self.create_service(SetBool, "/seer/arm", self.on_arm)
        self.p_esc, self.p_state = self.create_publisher(ThrusterPWM, "/seer/esc", 10), self.create_publisher(VehicleState, "/seer/state", 10)
        self.create_timer(0.05, self.tick)

    def on_cmd(self, m):
        self.axes = dict(surge=m.linear.x, sway=m.linear.y, heave=m.linear.z, yaw=m.angular.z, roll=m.angular.x)
        self.cmd_t = seconds(self); self.s.feed(self.cmd_t, max(abs(v) for v in self.axes.values()))

    def on_arm(self, req, res):
        res.success, res.message = self.s.request_arm(req.data, seconds(self)); self.get_logger().info(f"arm={req.data}: {res.message}"); return res

    def tick(self):
        now = seconds(self); armed = self.s.tick(now); age = self.s.link_age(now)
        esc = ThrusterPWM(); esc.header = header(self, "base_link")
        esc.microseconds = mixer.to_microseconds(mixer.mix(**self.axes)) if armed else mixer.neutral(); self.p_esc.publish(esc)
        st = VehicleState(); st.header = esc.header; st.armed, st.reason, st.leak = armed, self.s.reason, self.s.leak
        st.link_age = -1.0 if age is None else float(age); self.p_state.publish(st)


def main(): run(FcSim)
