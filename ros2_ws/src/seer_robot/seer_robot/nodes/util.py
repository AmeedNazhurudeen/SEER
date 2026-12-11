import math
from std_msgs.msg import Header


def header(node, frame):
    h = Header()
    h.stamp = node.get_clock().now().to_msg()
    h.frame_id = frame
    return h


def yaw_from_quat(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def set_yaw(q, yaw):
    q.x = q.y = 0.0
    q.z, q.w = math.sin(yaw / 2), math.cos(yaw / 2)


def seconds(node):
    return node.get_clock().now().nanoseconds * 1e-9


def run(node_class):
    """init, spin, and shut down quietly on Ctrl-C / launch shutdown (no traceback)."""
    import rclpy
    from rclpy.executors import ExternalShutdownException
    rclpy.init()
    node = node_class()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception:
        if rclpy.ok():                 # a genuine error while running: keep the traceback
            raise
        # otherwise ROS was already shutting down (e.g. "publisher's context is invalid"): a normal exit
    finally:
        if rclpy.ok():                 # only touch the node if the signal handler has not already closed the context
            node.destroy_node()
            rclpy.shutdown()
