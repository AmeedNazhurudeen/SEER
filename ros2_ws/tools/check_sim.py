"""End-to-end check of the SEER stack in simulation (fcu:=sim). Run via tools/run_check.sh (it launches the nodes and cleans up)."""
import glob, json, math, os, sys, time
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import SetParameters
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Image, Imu, Range
from std_msgs.msg import Float32, String
from std_srvs.srv import SetBool, Trigger
from seer_msgs.msg import AutopilotState, ModuleCommand, ModuleList, SystemAlert, ThrusterPWM, VehicleState
from seer_msgs.srv import PlugModule, UnplugModule

LOGDIR = sys.argv[1] if len(sys.argv) > 1 else None
rclpy.init(); n = Node("checker"); last, count, alerts, results = {}, {}, [], []
def sub(t, topic, qos=10):
    n.create_subscription(t, topic, lambda m, k=topic: (last.__setitem__(k, m), count.__setitem__(k, count.get(k, 0) + 1)), qos)
for t, k in [(Imu, "/seer/imu"), (Float32, "/seer/depth"), (Range, "/seer/sonar"), (Image, "/seer/camera/image"), (ThrusterPWM, "/seer/esc"), (VehicleState, "/seer/state"),
             (Odometry, "/seer/sim/truth"), (AutopilotState, "/seer/autopilot/state"), (String, "/seer/cmd_source"), (String, "/seer/status")]: sub(t, k)
sub(ModuleList, "/seer/modules", QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
n.create_subscription(SystemAlert, "/seer/alerts", lambda m: alerts.append((m.kind, m.level, m.message)), 50)
man = n.create_publisher(Twist, "/seer/cmd_vel_manual", 10); mcmd = n.create_publisher(ModuleCommand, "/seer/module_command", 10)

def spin(s):
    e = time.time() + s
    while time.time() < e: rclpy.spin_once(n, timeout_sec=0.02)
def wait(c, t, step=0.05):
    e = time.time() + t
    while time.time() < e:
        rclpy.spin_once(n, timeout_sec=step)
        try:
            if c(): return True
        except (KeyError, AttributeError, IndexError, ValueError): pass
    return False
def call(T, name, req, timeout=6.0):
    c = n.create_client(T, name)
    if not c.wait_for_service(timeout_sec=timeout): return None
    f = c.call_async(req); rclpy.spin_until_future_complete(n, f, timeout_sec=timeout); return f.result()
def drive(**k):
    t = Twist(); t.linear.x, t.linear.y, t.linear.z, t.angular.z = k.get("surge", 0.), k.get("sway", 0.), k.get("heave", 0.), k.get("yaw", 0.); man.publish(t)
def hold(s, **k):
    e = time.time() + s
    while time.time() < e: drive(**k); rclpy.spin_once(n, timeout_sec=0.02); time.sleep(0.03)
def pose():
    p = last["/seer/sim/truth"].pose.pose; return p.position.x, p.position.y, p.position.z, 2 * math.atan2(p.orientation.z, p.orientation.w)
def esc(): return [int(v) for v in last["/seer/esc"].microseconds]
def mods(): return {c.key: json.loads(c.reading_json or "{}") for c in last["/seer/modules"].modules}
def setbool(name, v): r = SetBool.Request(); r.data = v; return call(SetBool, name, r)
def check(name, ok, detail=""): results.append((name, bool(ok))); print(f"[{'PASS' if ok else 'FAIL'}] {name}  {detail}", flush=True)
def plug(slot, typ, name="M"): r = PlugModule.Request(); r.slot, r.module_type, r.name = slot, typ, name; return call(PlugModule, "/seer/plug_module", r)
def wrap(a): return (a + math.pi) % (2 * math.pi) - math.pi

# ---- 1. graph and rates ----
spin(4)
need = {"sim_world", "fc_sim", "teleop", "autopilot", "payload_manager", "data_logger", "status", "robot_state_publisher"}
miss = need - set(n.get_node_names()); check("all 8 expected nodes running", not miss, f"missing={sorted(miss)}" if miss else "")
c0 = dict(count); spin(3)
for tp, lo in [("/seer/imu", 40), ("/seer/depth", 40), ("/seer/sonar", 8), ("/seer/esc", 15), ("/seer/camera/image", 1.5), ("/seer/status", 0.8)]:
    hz = (count.get(tp, 0) - c0.get(tp, 0)) / 3; check(f"{tp} publishing", hz >= lo, f"{hz:.1f} Hz (want >= {lo})")
check("boots disarmed", not last["/seer/state"].armed, last["/seer/state"].reason)

# ---- 2. safety and manual driving ----
hold(1.5, surge=0.5)
check("thrust blocked while disarmed", esc() == [1500] * 6, str(esc())); check("vehicle did not move while disarmed", abs(pose()[0]) < 0.05, f"x={pose()[0]:.3f}")
drive(surge=0.5); r = setbool("/seer/arm", True)
check("arming refused while inputs non-zero", r is not None and not r.success, r.message if r else "no response")
hold(0.8); r = setbool("/seer/arm", True); spin(0.3)
check("arming accepted at zero input", r is not None and r.success and last["/seer/state"].armed, r.message if r else "")
p0 = pose(); hold(3, surge=0.5); p1 = pose()
check("forward: horizontal ESCs at 1700", esc()[:4] == [1700] * 4 and esc()[4:] == [1500, 1500], str(esc()))
check("forward: vehicle moved +x only", p1[0] - p0[0] > 0.5 and abs(p1[1] - p0[1]) < 0.2, f"dx={p1[0]-p0[0]:.2f} dy={p1[1]-p0[1]:.2f}")
hold(2); p0 = pose(); hold(2, sway=0.5); p1 = pose(); check("sway-left moves +y", p1[1] - p0[1] > 0.3, f"dy={p1[1]-p0[1]:.2f}")
hold(2); p0 = pose(); hold(1.5, yaw=0.5); p1 = pose(); check("positive yaw turns counter-clockwise (yaw increases)", wrap(p1[3] - p0[3]) > 0.2, f"dyaw={math.degrees(wrap(p1[3]-p0[3])):.0f} deg")
hold(1.5); hold(1.5, heave=-0.5); check("heave-down dives", last["/seer/depth"].data > 0.2, f"depth={last['/seer/depth'].data:.2f} m")
hold(1.0)

# ---- 3. plug and play (SEER's headline feature) ----
check("initial modules light:0 and env:0 detected", wait(lambda: sorted(mods()) == ["env:0", "light:0"], 4), str(sorted(mods())))
for slot, typ in [(2, "gripper"), (3, "sonar"), (4, "camera"), (5, "water_quality")]:
    r = plug(slot, typ); check(f"plug {typ} into slot {slot}", r is not None and r.success and wait(lambda t=typ: f"{t}:0" in mods(), 4), r.message if r else "")
check("six module types present", sorted(mods()) == sorted(["light:0", "env:0", "gripper:0", "sonar:0", "camera:0", "water_quality:0"]), str(sorted(mods())))
check("alert raised for module added", wait(lambda: any("added: water_quality:0" in a[2] for a in alerts), 3))
r = plug(2, "light"); check("plugging into an occupied slot is refused", r is not None and not r.success, r.message if r else "")
r = plug(4 + 5, "light"); check("plugging into a slot out of range is refused", r is not None and not r.success, r.message if r else "")
r = plug(7, "warp_drive"); check("unknown module type refused", r is not None and not r.success, r.message if r else "")
def mc(key, **p): m = ModuleCommand(); m.key, m.params_json = key, json.dumps(p); mcmd.publish(m)
mc("light:0", brightness=200); mc("gripper:0", angle=45); mc("camera:0", tilt_deg=-20); mc("sonar:0", ping=False)
check("light brightness reaches the module", wait(lambda: mods()["light:0"].get("brightness") == 200, 4), str(mods()["light:0"]))
check("gripper angle reaches the module", wait(lambda: mods()["gripper:0"].get("angle") == 45, 3)); check("camera tilt reaches the module", wait(lambda: mods()["camera:0"].get("tilt_deg") == -20, 3))
check("sonar ping flag reaches the module", wait(lambda: mods()["sonar:0"].get("ping") is False, 3))
check("env module reports depth that follows the depth sensor", wait(lambda: abs(mods()["env:0"].get("depth_m", -9) - last["/seer/depth"].data) < 0.6, 4), f"env={mods()['env:0']} sensor={last['/seer/depth'].data:.2f}")
check("water-quality module reports pH and turbidity", wait(lambda: 7.5 < mods()["water_quality:0"].get("ph", 0) < 8.5 and mods()["water_quality:0"].get("turbidity_ntu", 0) > 0, 3), str(mods()["water_quality:0"]))
alerts.clear(); mc("nothing:0", x=1); spin(1.0); check("command to a missing module is dropped with a warning", any("dropped" in a[2] for a in alerts))
r = UnplugModule.Request(); r.slot = 3; ur = call(UnplugModule, "/seer/unplug_module", r)
check("unplug accepted and module disappears", ur is not None and ur.success and wait(lambda: "sonar:0" not in mods(), 6))
check("alert raised for module removed", wait(lambda: any("removed: sonar:0" in a[2] for a in alerts), 3))
ur = call(UnplugModule, "/seer/unplug_module", r); check("unplugging an empty slot is refused", ur is not None and not ur.success, ur.message if ur else "")

# ---- 4. autopilot: depth + heading hold, with manual override ----
call(Trigger, "/seer/sim/reset", Trigger.Request()); hold(0.5); hold(2.5, heave=-0.5); hold(1.0)
setbool("/seer/autonomy", True); h = setbool("/seer/autopilot/hold", True); spin(0.5)
st = last["/seer/autopilot/state"]; td, ty = st.depth_target, math.radians(st.yaw_target_deg)
check("hold engaged at current depth/heading", st.mode == "hold" and td > 0.3, f"mode={st.mode} depth target={td:.2f} m")
hold(1.2, yaw=0.6, heave=0.5); check("manual input overrides the autopilot", last["/seer/cmd_source"].data == "manual", last["/seer/cmd_source"].data)
spin(12)
check("autopilot returned to the held depth", abs(last["/seer/depth"].data - td) < 0.3, f"depth={last['/seer/depth'].data:.2f} target={td:.2f}")
check("autopilot returned to the held heading", abs(wrap(pose()[3] - ty)) < math.radians(10), f"err={math.degrees(wrap(pose()[3]-ty)):.1f} deg")
check("command source is 'auto' again", last["/seer/cmd_source"].data == "auto", last["/seer/cmd_source"].data)
call(Trigger, "/seer/mission/stop", Trigger.Request())

# ---- 5. mission: two timed legs (heading, depth, duration, surge) ----
call(Trigger, "/seer/sim/reset", Trigger.Request()); hold(0.5)
s = call(Trigger, "/seer/mission/start", Trigger.Request()); check("mission start accepted", s is not None and s.success, s.message if s else "")
check("mission reports 'mission' mode", wait(lambda: last["/seer/autopilot/state"].mode == "mission", 3))
spin(6); hold(0.8, surge=-0.6); e = esc()
check("manual override beats the mission (reverse thrust)", e[:4] == [1260] * 4, str(e))
check("mission still running after the override", wait(lambda: last["/seer/autopilot/state"].mode == "mission", 3), last["/seer/autopilot/state"].mode)
done = wait(lambda: last["/seer/autopilot/state"].mode == "done", 40); x, y, z, yw = pose()
check("mission completes both legs", done, f"mode={last['/seer/autopilot/state'].mode} leg={last['/seer/autopilot/state'].leg}")
check("mission ended at the leg-2 heading (90 deg) and depth (1.5 m)", abs(wrap(yw - math.pi / 2)) < math.radians(12) and abs(-z - 1.5) < 0.4, f"yaw={math.degrees(yw):.0f} deg depth={-z:.2f}")
check("mission covered ground east then north", x > 1.0 and y > 1.0, f"x={x:.1f} y={y:.1f}")

# ---- 6. obstacle: drive toward the wall under a long leg ----
sp = SetParameters.Request(); pv = ParameterValue(type=ParameterType.PARAMETER_DOUBLE_ARRAY, double_array_value=[0.0, 1.0, 120.0, 0.6]); sp.parameters = [Parameter(name="legs", value=pv)]
pr = call(SetParameters, "/autopilot/set_parameters", sp); check("mission legs parameter updated at runtime", pr is not None and pr.results[0].successful)
call(Trigger, "/seer/sim/reset", Trigger.Request()); alerts.clear(); hold(0.5); call(Trigger, "/seer/mission/start", Trigger.Request())
smallest = 99.0; e = time.time() + 70
while time.time() < e and not last["/seer/autopilot/state"].blocked:
    rclpy.spin_once(n, timeout_sec=0.05); smallest = min(smallest, last["/seer/sonar"].range)
spin(2.0); smallest = min(smallest, last["/seer/sonar"].range)
check("autopilot reports the path BLOCKED", last["/seer/autopilot/state"].blocked, f"speed limit={last['/seer/autopilot/state'].speed_limit:.2f}")
check("vehicle stopped short of the wall (sonar range stayed above 0.3 m)", smallest > 0.3, f"closest={smallest:.2f} m")
check("obstacle alert raised", any(a[0] == "obstacle" and a[1] == "critical" for a in alerts)); call(Trigger, "/seer/mission/stop", Trigger.Request())

# ---- 7. leak injection: latched cut-off ----
hold(1.0); call(Trigger, "/seer/sim/inject_leak", Trigger.Request()); hold(0.8, surge=0.4)
check("leak disarms the vehicle", wait(lambda: not last["/seer/state"].armed and last["/seer/state"].reason == "leak", 3), last["/seer/state"].reason)
check("leak forces all thrusters to neutral", esc() == [1500] * 6, str(esc())); hold(0.3); r = setbool("/seer/arm", True)
check("re-arming refused while the leak is latched", r is not None and not r.success, r.message if r else "")

# ---- 8. log file ----
time.sleep(0.5)
if LOGDIR:
    fs = sorted(glob.glob(os.path.join(LOGDIR, "*.jsonl")))
    kinds = {} if not fs else {}
    for l in open(fs[-1]) if fs else []: k = json.loads(l)["kind"]; kinds[k] = kinds.get(k, 0) + 1
    check("log file recorded alerts, state, modules, autopilot and command source", all(k in kinds for k in ("alert", "state", "modules", "autopilot", "cmd_source")), str(kinds))
print("status line:", last["/seer/status"].data)
bad = [r for r in results if not r[1]]; print(f"\nRESULT: {len(results)-len(bad)}/{len(results)} checks passed" + (f"; FAILED: {[b[0] for b in bad]}" if bad else ""))
rclpy.shutdown()
