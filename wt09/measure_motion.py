#!/usr/bin/env python3
"""Log control feedback with simulation timestamps and one velocity source."""

import argparse
import csv
from contextlib import ExitStack
from math import atan2, cos, degrees, hypot, sin
from pathlib import Path
import subprocess
import time

from geometry_msgs.msg import Twist, TwistStamped
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState


WHEELS = ('left_wheel_joint', 'right_wheel_joint')
CASES = (
    ('T1', 0.2, 0.0), ('T2', -0.2, 0.0), ('T3', 0.0, 0.5),
    ('T4', 0.0, -0.5), ('T5', 0.2, 0.5), ('T6', 0.0, 0.0),
)


def stamp(header):
    return header.stamp.sec + header.stamp.nanosec * 1e-9


def yaw(orientation):
    q = orientation
    return atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y**2 + q.z**2))


class Recorder(Node):
    def __init__(self, out, files):
        super().__init__('wt09_measurement')
        self.case = 'ready'
        self.last = {}
        self.logs = {}
        fields = {
            'input': ('v', 'omega'),
            'limited': ('v', 'omega'),
            'joints': ('left', 'right'),
            'odom': ('frame', 'child', 'x', 'y', 'yaw', 'vx', 'vy', 'omega'),
            'gt': ('frame', 'child', 'x', 'y', 'yaw', 'vx', 'vy', 'omega'),
            'events': ('event', 'detail'),
        }
        for name, columns in fields.items():
            stream = files.enter_context((out / f'{name}.csv').open('w', newline=''))
            self.logs[name] = csv.writer(stream)
            self.logs[name].writerow(('case', 't', *columns))

        topics = [
            (Twist, '/cmd_vel', self.input),
            (TwistStamped, '/diff_drive_controller/cmd_vel_out', self.limited),
            (JointState, '/joint_states', self.wheels),
            (Odometry, '/odom', lambda msg: self.odometry('odom', msg)),
            (Odometry, '/ground_truth', lambda msg: self.odometry('gt', msg)),
        ]
        for msg_type, topic, callback in topics:
            self.create_subscription(msg_type, topic, callback, qos_profile_sensor_data)

    def now(self):
        return self.get_clock().now().nanoseconds / 1e9

    def log(self, name, timestamp, *values):
        self.logs[name].writerow((self.case, timestamp, *values))
        self.last[name] = values

    def input(self, msg):
        self.log('input', self.now(), msg.linear.x, msg.angular.z)

    def limited(self, msg):
        self.log('limited', stamp(msg.header), msg.twist.linear.x, msg.twist.angular.z)

    def wheels(self, msg):
        if all(name in msg.name for name in WHEELS):
            idx = [msg.name.index(name) for name in WHEELS]
            if max(idx) < len(msg.velocity):
                self.log('joints', stamp(msg.header), *(msg.velocity[i] for i in idx))

    def odometry(self, name, msg):
        pose = msg.pose.pose
        vel = msg.twist.twist
        self.log(name, stamp(msg.header), msg.header.frame_id, msg.child_frame_id,
                 pose.position.x, pose.position.y, yaw(pose.orientation),
                 vel.linear.x, vel.linear.y, vel.angular.z)

    def wait(self, condition, seconds, failure):
        deadline = time.monotonic() + seconds
        while not condition():
            if time.monotonic() >= deadline or not rclpy.ok():
                raise RuntimeError(failure)
            rclpy.spin_once(self, timeout_sec=0.05)

    def duration(self, seconds, send=None):
        start = self.now()
        next_at = start

        def tick():
            nonlocal next_at
            now = self.now()
            if now - start >= seconds:
                return True
            if send and now >= next_at:
                send()
                next_at = now + 0.049
            return False

        self.wait(tick, max(12, 6 * seconds), 'Simulation time stopped advancing')


def motion(node, legacy=False):
    node.wait(lambda: node.count_publishers('/cmd_vel') == 0, 4,
              'A competing velocity publisher is present')
    publisher = node.create_publisher(Twist, '/cmd_vel', 10)
    node.wait(lambda: len(node.get_subscriptions_info_by_topic('/cmd_vel')) >= 2, 5,
              'Controller did not subscribe to /cmd_vel')

    def command(v, omega):
        if node.count_publishers('/cmd_vel') != 1:
            raise RuntimeError('Competing velocity publisher appeared')
        msg = Twist()
        msg.linear.x, msg.angular.z = v, omega
        publisher.publish(msg)

    try:
        for name, v, omega in (CASES[1:2] if legacy else CASES):
            node.case = name
            node.log('events', node.now(), 'start', f'v={v}, omega={omega}')
            node.duration(2.5, lambda: command(v, omega))
            node.log('events', node.now(), 'measurement_end', '')
            node.case = f'{name}_settle'
            node.duration(0.8, lambda: command(0.0, 0.0))
            print(f'{name} complete', flush=True)
        if not legacy:
            node.case = 'timeout'
            node.log('events', node.now(), 'start', 'v=0.3, omega=0.0')
            node.duration(1.65, lambda: command(0.3, 0.0))
            node.log('events', node.now(), 'ceased_sending', 'No explicit zero in this window')
            node.duration(1.6)
            print('Timeout observation complete', flush=True)
    finally:
        if rclpy.ok() and node.count_publishers('/cmd_vel') == 1:
            command(0.0, 0.0)


def keyboard(node, window, capture=None):
    expected = (('i', 'forward'), (',', 'backward'), ('j', 'left'),
                ('l', 'right'), ('k', 'stop'))
    node.wait(lambda: node.count_publishers('/cmd_vel') == 1, 6, 'Teleop publisher did not appear')
    for key, case in expected:
        node.case = case
        before = node.last['gt']
        node.log('events', node.now(), 'key', key)
        key = 'comma' if key == ',' else key

        def send_key():
            if node.count_publishers('/cmd_vel') != 1:
                raise RuntimeError('Competing velocity publisher appeared during teleop')
            subprocess.run(['xdotool', 'key', '--window', window, '--delay', '0', key],
                           check=True, timeout=2)
        node.duration(1.1, send_key)
        end = node.last['gt']
        distance = hypot(end[2] - before[2], end[3] - before[3])
        heading = atan2(sin(end[4] - before[4]), cos(end[4] - before[4]))
        longitudinal = (end[2] - before[2]) * cos(before[4]) + (end[3] - before[3]) * sin(before[4])
        print(f'{case}: last Twist={node.last.get("input")}, '
              f'distance={distance:.4f} m, body dx={longitudinal:+.4f} m, '
              f'dyaw={degrees(heading):+.2f} deg', flush=True)
        if case == 'forward' and capture:
            subprocess.run(['import', '-window', 'root', str(capture)], check=True, timeout=5)
        if case != 'stop':
            node.case = f'{case}_settle'
            subprocess.run(['xdotool', 'key', '--window', window, 'k'], check=True, timeout=2)
            node.duration(0.38)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path)
    parser.add_argument('--window', help='xdotool window ID of an actual keyboard teleop node')
    parser.add_argument('--capture', type=Path, help='save an X11 screenshot during forward teleop')
    parser.add_argument('--legacy', action='store_true', help='only repeat reverse test in legacy')
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    rclpy.init(args=['--ros-args', '-p', 'use_sim_time:=true'])
    with ExitStack() as files:
        node = Recorder(args.output, files)
        try:
            required = {'gt', 'odom', 'joints'} if args.legacy else {'gt', 'odom', 'joints', 'limited'}
            node.wait(lambda: node.now() > 0 and required.issubset(node.last), 12,
                      'Required feedback topics or simulation time unavailable')
            if args.window:
                keyboard(node, args.window, args.capture)
            else:
                motion(node, args.legacy)
        finally:
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()


if __name__ == '__main__':
    main()
