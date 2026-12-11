"""SEER ROV.  ros2 launch seer_sim sim.launch.py [fcu:=sim|ardusub] [use_rviz:=true|false] [connection:=<mavlink url>] [log_dir:=<dir>]
fcu:=sim      simulated pool + flight-controller stand-in (no hardware, no ArduSub needed)
fcu:=ardusub  real ArduSub through MAVLink: ArduSub SITL, or a vehicle via BlueOS (see docs/06-blueos-and-software-stack.md)"""
import os
import urllib.parse
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _nodes(context):
    p = os.path.join(get_package_share_directory("seer_sim"), "config", "params.yaml"); model = get_package_share_directory("seer_model")
    fcu = LaunchConfiguration("fcu").perform(context); conn = LaunchConfiguration("connection").perform(context)
    # RViz fetches meshes as file:// URLs and does NOT percent-encode spaces, so a workspace path like ".../Marine Robotics/..." breaks package://.
    # Resolve the package:// URIs here, percent-encoded, so the model loads wherever the folder lives.
    urdf = open(os.path.join(model, "urdf", "seer.urdf")).read().replace("package://seer_model/", "file://" + urllib.parse.quote(model) + "/")
    n = lambda exe, name=None, params=None: Node(package="seer_robot", executable=exe, name=name or exe, parameters=[p] + (params or []), output="screen")
    out = [Node(package="robot_state_publisher", executable="robot_state_publisher", parameters=[{"robot_description": urdf}]),
           n("teleop"), n("autopilot"), n("payload_manager"), n("data_logger", params=[{"log_dir": LaunchConfiguration("log_dir").perform(context)}]), n("status")]
    out += [n("sim_world"), n("fc_sim")] if fcu == "sim" else [n("ardusub_link", params=[{"connection": conn}] if conn else None)]
    out.append(Node(package="rviz2", executable="rviz2", arguments=["-d", os.path.join(model, "rviz", "seer.rviz")], condition=IfCondition(LaunchConfiguration("use_rviz"))))
    return out


def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument("fcu", default_value="sim"), DeclareLaunchArgument("use_rviz", default_value="true"),
                              DeclareLaunchArgument("connection", default_value=""), DeclareLaunchArgument("log_dir", default_value=os.environ.get("SEER_LOG_DIR", "seer_logs")),
                              OpaqueFunction(function=_nodes)])
