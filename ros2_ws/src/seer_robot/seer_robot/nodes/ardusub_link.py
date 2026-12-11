"""ROS 2 <-> ArduSub over MAVLink (pymavlink). This is the node that talks to the real flight controller; it replaces fc_sim + sim_world.
Connection (param `connection`):
  SITL on this machine .......... tcp:127.0.0.1:5760
  Through BlueOS ................ udpin:0.0.0.0:14551   (BlueOS: MAVLink Endpoints -> add a UDP *client* endpoint to this computer's IP, port 14551)
  Directly on a serial FC ....... /dev/ttyACM0,115200
MAVROS can replace this node later (same job, more features); this one needs only pymavlink.
Frames: MAVLink is NED/FRD, SEER is x fwd / y left / z up. yaw_ros = -yaw_ned, pitch_ros = -pitch_ned, roll_ros = roll_ned; sway(+left) = -MAVLink y;
yaw(+CCW) = -MAVLink r; heave(+up) = (z-500)/500."""
import math
import threading
import time
import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from geometry_msgs.msg import Twist
from sensor_msgs.msg import Imu, Range
from std_msgs.msg import Float32
from std_srvs.srv import SetBool
from seer_msgs.msg import SystemAlert, ThrusterPWM, VehicleState
from seer_msgs.srv import SetMode
from seer_robot.nodes.util import header, seconds


def quat_from_rpy(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r / 2), math.sin(r / 2), math.cos(p / 2), math.sin(p / 2), math.cos(y / 2), math.sin(y / 2)
    return (sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy, cr * cp * sy - sr * sp * cy, cr * cp * cy + sr * sp * sy)   # x, y, z, w


class ArduSubLink(Node):
    def __init__(self):
        super().__init__("ardusub_link")
        self.declare_parameter("connection", "tcp:127.0.0.1:5760"); self.declare_parameter("default_mode", "MANUAL")
        self.cg = ReentrantCallbackGroup(); self.lock = threading.Lock()
        self.mav, self.connected, self.armed, self.mode = None, False, False, "?"
        self.att, self.depth, self.servo, self.rng, self.texts, self.cmd, self.cmd_t = None, None, None, None, [], (0., 0., 0., 0.), None
        self.create_subscription(Twist, "/seer/cmd_vel", self.on_cmd, 10, callback_group=self.cg)
        self.create_service(SetBool, "/seer/arm", self.on_arm, callback_group=self.cg); self.create_service(SetMode, "/seer/set_mode", self.on_mode, callback_group=self.cg)
        self.p_state, self.p_esc = self.create_publisher(VehicleState, "/seer/state", 10), self.create_publisher(ThrusterPWM, "/seer/esc", 10)
        self.p_imu, self.p_depth = self.create_publisher(Imu, "/seer/imu", 10), self.create_publisher(Float32, "/seer/depth", 10)
        self.p_sonar, self.p_alert = self.create_publisher(Range, "/seer/sonar", 10), self.create_publisher(SystemAlert, "/seer/alerts", 10)
        threading.Thread(target=self.reader, daemon=True).start()
        self.create_timer(0.05, self.tick, callback_group=self.cg); self.create_timer(1.0, self.beat, callback_group=self.cg)

    # ---- MAVLink reader thread (the only place that reads) ----
    def reader(self):
        from pymavlink import mavutil
        conn = self.get_parameter("connection").value
        while rclpy.ok():
            try:
                m = mavutil.mavlink_connection(conn, source_system=255, source_component=190)
                if m.wait_heartbeat(timeout=10) is None: raise TimeoutError("no heartbeat")
                with self.lock: self.mav, self.connected = m, True
                self.get_logger().info(f"connected to system {m.target_system} via {conn}")
                m.mav.request_data_stream_send(m.target_system, m.target_component, mavutil.mavlink.MAV_DATA_STREAM_ALL, 20, 1)
                if self.get_parameter("default_mode").value: self.set_mode(self.get_parameter("default_mode").value)
                while rclpy.ok():
                    msg = m.recv_match(blocking=True, timeout=0.5)
                    if msg is None: continue
                    t = msg.get_type()
                    with self.lock:
                        if t == "HEARTBEAT" and msg.get_srcSystem() == m.target_system and msg.type != 6:
                            self.armed = bool(msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED); self.mode = mavutil.mode_string_v10(msg)
                        elif t == "ATTITUDE": self.att = (msg.roll, msg.pitch, msg.yaw, msg.yawspeed)
                        elif t == "VFR_HUD": self.depth = -msg.alt
                        elif t == "SERVO_OUTPUT_RAW": self.servo = [getattr(msg, f"servo{i}_raw") for i in range(1, 7)]
                        elif t == "DISTANCE_SENSOR": self.rng = msg.current_distance / 100.0            # BlueOS forwards Ping sonar as DISTANCE_SENSOR (cm)
                        elif t == "STATUSTEXT": self.texts.append(msg.text)
            except Exception as e:                                                                            # retry forever: the FC or BlueOS may start later
                with self.lock: self.connected, self.mav = False, None
                self.get_logger().warn(f"MAVLink link down ({str(e)[:60]}); retrying"); time.sleep(2.0)

    def send(self, fn):
        with self.lock:
            if self.mav is None: return False
            fn(self.mav); return True

    def set_mode(self, name):
        with self.lock:
            m = self.mav
            if m is None: return False, "not connected"
            mp = m.mode_mapping()
            if name not in mp: return False, f"unknown mode {name}; use {sorted(mp)}"
            m.set_mode(mp[name]); return True, f"mode {name} requested"

    # ---- ROS side ----
    def on_cmd(self, m): self.cmd, self.cmd_t = (m.linear.x, -m.linear.y, m.linear.z, -m.angular.z), seconds(self)

    def on_arm(self, req, res):
        if not self.send(lambda m: m.mav.command_long_send(m.target_system, m.target_component, 400, 0, 1 if req.data else 0, 0, 0, 0, 0, 0, 0)):
            res.success, res.message = False, "not connected to the flight controller"; return res
        end = time.time() + 3.0
        while time.time() < end:
            with self.lock:
                if self.armed == req.data: res.success, res.message = True, "armed" if req.data else "disarmed"; return res
            time.sleep(0.05)
        with self.lock: why = self.texts[-1] if self.texts else "no reason given"
        res.success, res.message = False, f"flight controller did not {'arm' if req.data else 'disarm'}: {why}"; return res

    def on_mode(self, req, res): res.success, res.message = self.set_mode(req.mode); return res

    def beat(self):
        from pymavlink import mavutil
        self.send(lambda m: m.mav.heartbeat_send(mavutil.mavlink.MAV_TYPE_GCS, mavutil.mavlink.MAV_AUTOPILOT_INVALID, 0, 0, 0))

    def tick(self):
        fresh = self.cmd_t is not None and seconds(self) - self.cmd_t < 0.5
        x, y, z, r = self.cmd if fresh else (0., 0., 0., 0.)
        cl = lambda v, lo, hi: int(max(lo, min(hi, v)))
        self.send(lambda m: m.mav.manual_control_send(m.target_system, cl(x * 1000, -1000, 1000), cl(y * 1000, -1000, 1000), cl(500 + z * 500, 0, 1000), cl(r * 1000, -1000, 1000), 0))
        with self.lock: att, depth, servo, rng, armed, mode, conn, texts, self.texts = self.att, self.depth, self.servo, self.rng, self.armed, self.mode, self.connected, self.texts, []
        st = VehicleState(); st.header = header(self, "base_link"); st.armed, st.reason, st.leak, st.link_age = armed, (mode if conn else "no link"), False, 0.0 if conn else -1.0
        self.p_state.publish(st)
        if att:
            im = Imu(); im.header = header(self, "imu_link"); q = quat_from_rpy(att[0], -att[1], -att[2]); im.orientation.x, im.orientation.y, im.orientation.z, im.orientation.w = q
            im.angular_velocity.z = -att[3]; self.p_imu.publish(im)
        if depth is not None: self.p_depth.publish(Float32(data=float(depth)))
        if servo:
            e = ThrusterPWM(); e.header = header(self, "base_link"); e.microseconds = [max(0, min(65535, int(v))) for v in servo]; self.p_esc.publish(e)
        if rng is not None:
            r_ = Range(); r_.header = header(self, "sonar_link"); r_.radiation_type = Range.ULTRASOUND; r_.field_of_view, r_.min_range, r_.max_range, r_.range = 0.2, 0.1, 30.0, float(rng); self.p_sonar.publish(r_)
        for t in texts:
            a = SystemAlert(); a.header = header(self, "base_link"); a.kind, a.level, a.message = "flight_controller", "info", t; self.p_alert.publish(a)


def main():
    rclpy.init(); node = ArduSubLink(); ex = MultiThreadedExecutor(num_threads=4); ex.add_node(node)
    try: ex.spin()
    except (KeyboardInterrupt, ExternalShutdownException): pass
    finally:
        if rclpy.ok(): node.destroy_node(); rclpy.shutdown()
