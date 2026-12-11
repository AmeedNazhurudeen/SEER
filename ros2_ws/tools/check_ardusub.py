"""Check the SEER ROS 2 stack against REAL ArduSub firmware (SITL) through MAVLink, the same interface BlueOS exposes. Run via tools/run_ardusub_check.sh."""
import math, time
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from sensor_msgs.msg import Imu
from std_srvs.srv import SetBool
from seer_msgs.msg import ModuleList, ThrusterPWM, VehicleState
from seer_msgs.srv import PlugModule, SetMode
from rclpy.qos import DurabilityPolicy, QoSProfile

rclpy.init(); n = Node("checker"); last, results = {}, []
for t, k in [(VehicleState, "/seer/state"), (ThrusterPWM, "/seer/esc"), (Imu, "/seer/imu")]: n.create_subscription(t, k, lambda m, k=k: last.__setitem__(k, m), 10)
n.create_subscription(ModuleList, "/seer/modules", lambda m: last.__setitem__("mods", m), QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
wz, rec = [], [False]
n.create_subscription(Imu, "/seer/imu", lambda m: rec[0] and wz.append(m.angular_velocity.z), 10)
man = n.create_publisher(Twist, "/seer/cmd_vel_manual", 10)
def spin(s):
    e = time.time() + s
    while time.time() < e: rclpy.spin_once(n, timeout_sec=0.02)
def wait(c, t):
    e = time.time() + t
    while time.time() < e:
        rclpy.spin_once(n, timeout_sec=0.05)
        try:
            if c(): return True
        except (KeyError, AttributeError): pass
    return False
def call(T, name, req, timeout=8.0):
    c = n.create_client(T, name)
    if not c.wait_for_service(timeout_sec=timeout): return None
    f = c.call_async(req); rclpy.spin_until_future_complete(n, f, timeout_sec=timeout + 6); return f.result()
def hold(s, **k):
    e = time.time() + s
    while time.time() < e:
        t = Twist(); t.linear.x, t.linear.y, t.linear.z, t.angular.z = k.get("surge", 0.), k.get("sway", 0.), k.get("heave", 0.), k.get("yaw", 0.); man.publish(t); rclpy.spin_once(n, timeout_sec=0.02); time.sleep(0.03)
def check(name, ok, detail=""): results.append((name, bool(ok))); print(f"[{'PASS' if ok else 'FAIL'}] {name}  {detail}", flush=True)
def esc(): return [int(v) for v in last["/seer/esc"].microseconds]
def yaw(): q = last["/seer/imu"].orientation; return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
def wrap(a): return (a + math.pi) % (2 * math.pi) - math.pi

spin(2)
check("ardusub_link node running (fc_sim and sim_world are NOT)", "ardusub_link" in n.get_node_names() and "fc_sim" not in n.get_node_names() and "sim_world" not in n.get_node_names())
ok = wait(lambda: last["/seer/state"].reason not in ("no link", "") and last["/seer/state"].link_age >= 0, 60)
check("MAVLink link to ArduSub established", ok, f"flight mode reported: {last['/seer/state'].reason}")
r = SetMode.Request(); r.mode = "MANUAL"; res = call(SetMode, "/seer/set_mode", r); check("set flight mode MANUAL", res is not None and res.success and wait(lambda: last["/seer/state"].reason == "MANUAL", 6), res.message if res else "")
check("vehicle starts disarmed", not last["/seer/state"].armed)
arm = SetBool.Request(); arm.data = True; res = None; t0 = time.time()
while time.time() - t0 < 90:                                                   # ArduSub refuses to arm until its pre-arm checks pass
    hold(0.5); res = call(SetBool, "/seer/arm", arm)
    if res is not None and res.success: break
check("ArduSub accepts arming through ROS", res is not None and res.success and wait(lambda: last["/seer/state"].armed, 4), f"{res.message if res else 'no response'} (after {time.time()-t0:.0f}s)")
hold(1.5); check("zero input -> all six ESC outputs neutral", all(abs(v - 1500) <= 5 for v in esc()[:6]), str(esc()))
hold(2.0, surge=0.5); e = esc()
check("forward: ArduSub vectored mixing (motors 1,2 astern, 3,4 ahead; verticals neutral)", e[0] < 1450 and e[1] < 1450 and e[2] > 1550 and e[3] > 1550 and abs(e[4] - 1500) < 30 and abs(e[5] - 1500) < 30, str(e))
hold(1.0); pats = {}
for name, k in (("sway left", dict(sway=0.5)), ("heave up", dict(heave=0.5)), ("yaw ccw", dict(yaw=0.5))): hold(2.0, **k); pats[name] = esc(); hold(1.0)
print("  info (ESC pattern per axis, ArduSub motor order 1-6):", pats)
check("each axis produces a distinct, non-neutral ESC pattern", all(max(abs(v - 1500) for v in p) > 50 for p in pats.values()) and len({tuple(p) for p in pats.values()}) == 3)
wz.clear(); rec[0] = True; hold(3.0, yaw=0.6); rec[0] = False; hold(1.0); w = sum(wz[len(wz) // 2:]) / max(1, len(wz) - len(wz) // 2)
check("CCW yaw command -> positive ROS angular velocity z (counter-clockwise), measured from ArduSub ATTITUDE", w > 0.2, f"mean wz={w:+.2f} rad/s over the 2nd half of 3 s")
wz.clear(); rec[0] = True; hold(3.0, yaw=-0.6); rec[0] = False; hold(1.0); w2 = sum(wz[len(wz) // 2:]) / max(1, len(wz) - len(wz) // 2)
check("CW yaw command -> negative ROS angular velocity z", w2 < -0.2, f"mean wz={w2:+.2f} rad/s")
pl = PlugModule.Request(); pl.slot, pl.module_type, pl.name = 3, "sonar", "SONAR"; res = call(PlugModule, "/seer/plug_module", pl)
check("plug-and-play still works alongside ArduSub (payload bus is independent of the flight controller)", res is not None and res.success and wait(lambda: "sonar:0" in [c.key for c in last["mods"].modules], 5))
arm.data = False; res = call(SetBool, "/seer/arm", arm); check("ArduSub accepts disarming through ROS", res is not None and res.success and wait(lambda: not last["/seer/state"].armed, 4), res.message if res else "")
bad = [r for r in results if not r[1]]; print(f"\nRESULT: {len(results)-len(bad)}/{len(results)} checks passed" + (f"; FAILED: {[b[0] for b in bad]}" if bad else "")); rclpy.shutdown()
