"""PLUG-AND-PLAY payload manager (SEER's headline feature, Feb 2023). Eight slots; every module announces itself with a 17-byte identity card;
this node scans, publishes /seer/modules (latched), draws RViz markers at the slot frames, and routes /seer/module_command.
Hot-plug in simulation:  ros2 service call /seer/plug_module seer_msgs/srv/PlugModule "{slot: 3, module_type: sonar, name: SONAR}" """
import json
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Float32
from visualization_msgs.msg import Marker, MarkerArray
from seer_msgs.msg import ModuleCard, ModuleCommand, ModuleList, SystemAlert
from seer_msgs.srv import PlugModule, UnplugModule
from seer_robot import payload
from seer_robot.nodes.util import header, run

COL = {payload.LIGHT: (1.0, 0.9, 0.2), payload.ENV: (0.3, 0.8, 0.3), payload.GRIPPER: (1.0, 0.6, 0.3), payload.SONAR: (0.8, 0.4, 0.9),
       payload.CAMERA: (0.0, 0.6, 0.6), payload.WATER_QUALITY: (0.3, 0.6, 1.0), payload.GENERIC: (0.7, 0.7, 0.7)}


class PayloadManager(Node):
    def __init__(self):
        super().__init__("payload_manager")
        self.declare_parameter("initial_modules", ["light@0", "env@1"]); self.declare_parameter("scan_period_s", 1.0)
        self.bus, self.depth = payload.SlotBus(), 0.0; self.reg = payload.Registry(self.bus)
        for spec in self.get_parameter("initial_modules").value:
            kind, _, slot = spec.partition("@"); self.bus.plug(int(slot), payload.NAME_TO_TYPE[kind], kind.upper()[:8])
        lat = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.p_mods, self.p_marks = self.create_publisher(ModuleList, "/seer/modules", lat), self.create_publisher(MarkerArray, "/seer/module_markers", lat)
        self.p_alert = self.create_publisher(SystemAlert, "/seer/alerts", 10)
        self.create_subscription(ModuleCommand, "/seer/module_command", self.on_command, 10)
        self.create_subscription(Float32, "/seer/depth", lambda m: setattr(self, "depth", m.data), 10)
        self.create_service(PlugModule, "/seer/plug_module", self.on_plug); self.create_service(UnplugModule, "/seer/unplug_module", self.on_unplug)
        self.create_timer(self.get_parameter("scan_period_s").value, self.scan); self.scan()

    def alert(self, level, msg):
        a = SystemAlert(); a.header = header(self, "base_link"); a.kind, a.level, a.message = "module", level, msg; self.p_alert.publish(a)

    def on_plug(self, req, res):
        try:
            if req.module_type not in payload.NAME_TO_TYPE: raise ValueError(f"unknown module type '{req.module_type}'; use {sorted(payload.NAME_TO_TYPE)}")
            self.bus.plug(req.slot, payload.NAME_TO_TYPE[req.module_type], (req.name or req.module_type)[:8]); res.success, res.message = True, f"plugged {req.module_type} into slot {req.slot}"
        except ValueError as e: res.success, res.message = False, str(e)
        return res

    def on_unplug(self, req, res):
        try: self.bus.unplug(req.slot); res.success, res.message = True, f"unplugged slot {req.slot}"
        except ValueError as e: res.success, res.message = False, str(e)
        return res

    def on_command(self, m):
        try: ok = self.reg.command(m.key, json.loads(m.params_json or "{}"))
        except (ValueError, TypeError): ok = False
        if not ok: self.alert("warning", f"command to '{m.key}' dropped (module missing or not commandable)")

    def scan(self):
        added, removed = self.reg.scan()
        for k in added: self.alert("info", f"module added: {k}")
        for k in removed: self.alert("warning", f"module removed: {k}")
        d = self.depth                                                          # placeholder water: 28.3 C, pH 8.1, 1.2 NTU (simulation values)
        self.reg.set_environment(d, 28.3 - 0.03 * d, 8.1 - 0.001 * d, 1.2)
        msg = ModuleList(); msg.header = header(self, "base_link")
        for key, m in sorted(self.reg.mods.items(), key=lambda kv: kv[1]["slot"]):
            c = ModuleCard(); c.slot, c.key, c.type_id, c.name, c.hw_rev, c.channels, c.instance = m["slot"], key, m["type_id"], m["name"], m["hw_rev"], m["channels"], m["instance"]
            c.reading_json = self.reg.reading_json(key); msg.modules.append(c)
        msg.rejected = [f"slot {s}: {w}" for s, w in self.reg.rejected.items()]; self.p_mods.publish(msg); self.p_marks.publish(self.markers(msg))

    def markers(self, ml):
        arr = MarkerArray(); w = Marker(); w.header = header(self, "base_link"); w.action = Marker.DELETEALL; arr.markers.append(w)
        for c in ml.modules:
            r, g, b = COL[c.type_id]
            box = Marker(); box.header = header(self, f"slot_{c.slot}"); box.ns, box.id, box.type = "module", c.slot, Marker.CUBE; box.pose.orientation.w = 1.0
            box.scale.x = box.scale.y = box.scale.z = 0.06; box.color.r, box.color.g, box.color.b, box.color.a = r, g, b, 0.9
            t = Marker(); t.header = header(self, f"slot_{c.slot}"); t.ns, t.id, t.type = "label", c.slot, Marker.TEXT_VIEW_FACING; t.pose.orientation.w = 1.0
            t.pose.position.z, t.scale.z, t.text = 0.09, 0.05, c.key; t.color.r = t.color.g = t.color.b = t.color.a = 1.0; arr.markers += [box, t]
        return arr


def main(): run(PayloadManager)
