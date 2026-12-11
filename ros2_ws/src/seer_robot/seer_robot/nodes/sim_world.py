"""Simulated pool: vehicle physics (placeholder numbers) + the sensors SEER/AMROV has: IMU, depth, forward sonar, camera, leak probe.
Subscribes /seer/esc; publishes /seer/imu /seer/depth /seer/sonar /seer/camera/image /seer/leak /seer/sim/truth.
Services: /seer/sim/inject_leak, /seer/sim/reset."""
import random
import numpy as np
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Image, Imu, Range
from std_msgs.msg import Bool, Float32
from std_srvs.srv import Trigger
from seer_msgs.msg import ThrusterPWM
from seer_robot import mixer
from seer_robot.dynamics import VehicleSim
from seer_robot.nodes.util import header, seconds, set_yaw, run

DT = 0.02


class SimWorld(Node):
    def __init__(self):
        super().__init__("sim_world")
        for n, v in (("pool_half_x", 8.0), ("pool_half_y", 5.0), ("seabed_depth", 10.0), ("noise", 0.01)): self.declare_parameter(n, v)
        g = lambda n: self.get_parameter(n).value
        self.px, self.py, self.sb, self.noise = g("pool_half_x"), g("pool_half_y"), g("seabed_depth"), g("noise")
        self.sim = VehicleSim(pool=(self.px, self.py), seabed=self.sb)
        self.norm, self.last_esc, self.leak, self.n = [0.0] * 6, None, False, 0
        self.create_subscription(ThrusterPWM, "/seer/esc", self.on_esc, 10)
        self.p_imu, self.p_depth = self.create_publisher(Imu, "/seer/imu", 10), self.create_publisher(Float32, "/seer/depth", 10)
        self.p_sonar, self.p_cam = self.create_publisher(Range, "/seer/sonar", 10), self.create_publisher(Image, "/seer/camera/image", 2)
        self.p_leak, self.p_truth = self.create_publisher(Bool, "/seer/leak", 10), self.create_publisher(Odometry, "/seer/sim/truth", 10)
        self.create_service(Trigger, "/seer/sim/inject_leak", self.on_leak)
        self.create_service(Trigger, "/seer/sim/reset", self.on_reset)
        self.create_timer(DT, self.step)

    def on_esc(self, m): self.norm, self.last_esc = mixer.from_microseconds(list(m.microseconds)), seconds(self)

    def on_leak(self, req, res):
        self.leak, res.success, res.message = True, True, "leak injected (latched in the vehicle until power-cycle)"; return res

    def on_reset(self, req, res):
        self.sim = VehicleSim(pool=(self.px, self.py), seabed=self.sb); self.norm = [0.0] * 6; res.success, res.message = True, "pose reset to origin"; return res

    def nz(self, v): return v + random.gauss(0.0, self.noise)

    def step(self):
        if self.last_esc is None or seconds(self) - self.last_esc > 0.5: self.norm = [0.0] * 6          # ESC failsafe: silence = neutral
        s = self.sim; s.step(self.norm, DT); self.n += 1
        imu = Imu(); imu.header = header(self, "imu_link"); set_yaw(imu.orientation, self.nz(s.yaw)); imu.angular_velocity.z = self.nz(s.r)
        self.p_imu.publish(imu); self.p_depth.publish(Float32(data=float(self.nz(s.depth)))); self.p_leak.publish(Bool(data=self.leak))
        t = Odometry(); t.header = header(self, "world"); t.pose.pose.position.x, t.pose.pose.position.y, t.pose.pose.position.z = s.x, s.y, s.z
        set_yaw(t.pose.pose.orientation, s.yaw); self.p_truth.publish(t)
        if self.n % 5 == 0:
            r = Range(); r.header = header(self, "sonar_link"); r.radiation_type = Range.ULTRASOUND
            r.field_of_view, r.min_range, r.max_range, r.range = 0.2, 0.1, 20.0, float(self.nz(s.sonar(20.0))); self.p_sonar.publish(r)
        if self.n % 25 == 0:
            b = int(max(40, 255 - 20 * s.depth)); img = np.zeros((120, 160, 3), np.uint8); img[..., 2], img[..., 1] = b, b // 2; img[::10, :, 0] = 255
            m = Image(); m.header = header(self, "camera_link"); m.height, m.width, m.encoding, m.step, m.data = 120, 160, "rgb8", 480, img.tobytes(); self.p_cam.publish(m)


def main(): run(SimWorld)
