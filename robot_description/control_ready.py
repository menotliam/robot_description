"""Gate navigation on the simulator's odometry, scan, wheel feedback and TF."""

from time import monotonic

from nav_msgs.msg import Odometry
import rclpy
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import JointState, LaserScan
from tf2_ros import Buffer, TransformListener


def main():
    rclpy.init()
    node = rclpy.create_node('control_ready')
    require_control = node.declare_parameter('require_control', True).value
    require_scan = node.declare_parameter('require_scan', True).value
    received = set()

    def scan(message):
        if message.ranges and message.header.frame_id:
            received.add('scan')

    def odom(message):
        if message.header.frame_id == 'odom' and message.child_frame_id == 'base_footprint':
            received.add('odom')

    def joints(message):
        if {'left_wheel_joint', 'right_wheel_joint'}.issubset(message.name):
            received.add('joints')

    node.create_subscription(LaserScan, '/scan', scan, qos_profile_sensor_data)
    node.create_subscription(Odometry, '/odom', odom, qos_profile_sensor_data)
    node.create_subscription(JointState, '/joint_states', joints, qos_profile_sensor_data)
    buffer = Buffer()
    listener = TransformListener(buffer, node)
    deadline = monotonic() + 30
    requirements = {'clock', 'odom', 'joints', 'tf', 'cmd_vel'}
    if require_scan:
        requirements.add('scan')
    missing = requirements - received
    try:
        while rclpy.ok() and monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
            if node.get_clock().now().nanoseconds > 0:
                received.add('clock')
            if all(buffer.can_transform('odom', frame, Time())
                   for frame in ('base_footprint', 'base_link', 'lidar_link')):
                received.add('tf')
            subscribers = node.get_subscriptions_info_by_topic('/cmd_vel')
            if any(info.topic_type == 'geometry_msgs/msg/Twist'
                   and (not require_control or info.node_name == 'diff_drive_controller')
                   for info in subscribers):
                received.add('cmd_vel')
            missing = requirements - received
            if not missing:
                node.get_logger().info(f'Simulation data ready: {", ".join(sorted(requirements))}')
                return 0
        node.get_logger().error(f'Readiness timed out. Missing: {", ".join(sorted(missing))}')
        return 1
    finally:
        listener.unregister()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
