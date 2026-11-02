#!/usr/bin/env python3
"""nav_mission.py - PSE_ROS_WT_07: gui lan luot cac goal NavigateToPose va GHI LAI moi thu de do.

    ros2 run robot_description nav_mission                         # ca nhiem vu A..F
    ros2 run robot_description nav_mission --ros-args -p goals:="['A','B']" -p run_name:=thu1

Chay SAU khi navigation.launch.py da len (RViz thay ban do, robot, costmap). Node tu doi action
server /navigate_to_pose san sang (tuc la bt_navigator da duoc lifecycle manager activate).

Cac goal (frame map; goc frame map = tu the spawn 0; -1,8 trong world; xem tools/wt07_world.py):
    A  (2,60; 0,00;  90 do)  goc dong nam. Duong thang tu S cat ngang hop tim KHONG co trong ban do
    B  (2,60; 3,10; 180 do)  goc dong bac
    C  (-2,75; 3,10; -90 do) goc tay bac
    D  (-2,75; 0,00;   0 do) goc tay nam
    E  (0,00; 0,00;    0 do) ve diem xuat phat. Ngay khi robot vua roi D (x >= -2,55), node goi
                             /spawn_entity cua Gazebo de "tha" mot hop 0,6 m tai (-1,0; 0,0) chan
                             ngang duong: vat can XUAT HIEN GIUA CHUNG, khong co trong lan lap duong dau
    F  (0,00; 1,80;    0 do) TAM KHOI ISLAND: khong toi duoc -> xem Behavior Tree phuc hoi roi bo cuoc

Ghi vao <out_dir>/<run_name>/ (mac dinh ~/wt07_logs/mission_<gio>/):
    goals.csv        tom tat tung goal: ket qua, thoi gian, quang duong, sai so cuoi, so recovery
    feedback.csv     feedback cua action: distance_remaining, number_of_recoveries, ...
    amcl.csv         /amcl_pose (chi phat khi bo loc cap nhat) + sai so so voi ground truth CUNG thoi diem
    loc.csv          10 Hz: tu the Nav2 dang dung = TF map->base_footprint (AMCL map->odom x odometry),
                     so voi ground truth cung thoi diem -> sai so dinh vi that su
    ground_truth.csv /ground_truth cua Gazebo (frame world) va doi sang frame map theo tu the spawn
    cmd_vel.csv      /cmd_vel_nav (dau ra controller) va /cmd_vel (sau velocity smoother / behavior)
    plans.jsonl      moi duong /plan cua planner (thoi diem, do dai, cac diem da thua bot)
    bt_log.csv       /behavior_tree_log: nut nao cua Behavior Tree doi trang thai luc nao
    events.csv       moc thoi gian: gui goal, goal duoc nhan, ket qua
"""

import csv
import json
import math
import os
import threading
import time
from collections import deque
from datetime import datetime

import rclpy
from action_msgs.msg import GoalStatus
from gazebo_msgs.srv import SpawnEntity
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist
from nav2_msgs.action import NavigateToPose
from nav2_msgs.msg import BehaviorTreeLog
from nav_msgs.msg import Odometry, Path
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener

GOALS = {
    'A': ('A_dong_nam_qua_vat_can', 2.60, 0.00, 90.0),
    'B': ('B_dong_bac', 2.60, 3.10, 180.0),
    'C': ('C_tay_bac', -2.75, 3.10, -90.0),
    'D': ('D_tay_nam', -2.75, 0.00, 0.0),
    'E': ('E_ve_xuat_phat', 0.00, 0.00, 0.0),
    'F': ('F_trong_island_khong_toi_duoc', 0.00, 1.80, 0.0),
}
BOX_SDF = '''<?xml version="1.0"?>
<sdf version="1.6"><model name="{name}"><static>true</static><link name="link">
<collision name="c"><geometry><box><size>{s} {s} 0.5</size></box></geometry></collision>
<visual name="v"><geometry><box><size>{s} {s} 0.5</size></box></geometry>
<material><script><uri>file://media/materials/scripts/gazebo.material</uri><name>Gazebo/Red</name></script></material>
</visual></link></model></sdf>'''

STATUS = {GoalStatus.STATUS_SUCCEEDED: 'SUCCEEDED', GoalStatus.STATUS_ABORTED: 'ABORTED',
          GoalStatus.STATUS_CANCELED: 'CANCELED', GoalStatus.STATUS_UNKNOWN: 'UNKNOWN'}


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def stamp_s(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


class Csv:
    def __init__(self, path, header):
        self.f = open(path, 'w', newline='')
        self.w = csv.writer(self.f)
        self.w.writerow(header)
        self.lock = threading.Lock()

    def row(self, *vals):
        with self.lock:
            self.w.writerow([f'{v:.4f}' if isinstance(v, float) else v for v in vals])

    def flush(self):
        with self.lock:
            self.f.flush()

    def close(self):
        with self.lock:
            self.f.close()


class NavMission(Node):
    def __init__(self):
        super().__init__('nav_mission', parameter_overrides=[
            rclpy.Parameter('use_sim_time', rclpy.Parameter.Type.BOOL, True)])
        self.declare_parameter('goals', ['A', 'B', 'C', 'D', 'E', 'F'])
        self.declare_parameter('run_name', '')
        self.declare_parameter('out_dir', os.path.expanduser('~/wt07_logs'))
        self.declare_parameter('goal_timeout', 240.0)     # s (thoi gian mo phong) cho moi goal
        self.declare_parameter('pause', 3.0)              # s nghi giua hai goal (de do sai so cuoi)
        self.declare_parameter('spawn', [0.0, -1.8, 0.0])  # tu the spawn = goc frame map trong world
        # Vat can xuat hien giua chung: tren goal nao, khi robot (ground truth, frame map) co x >= nguong
        self.declare_parameter('drop_on_goal', 'E')        # '' = tat
        self.declare_parameter('drop_trigger_x', -2.55)
        self.declare_parameter('drop_xy', [-1.0, 0.0])     # tam hop, frame map
        self.declare_parameter('drop_size', 0.6)

        name = self.get_parameter('run_name').value or datetime.now().strftime('mission_%Y%m%d_%H%M%S')
        self.out = os.path.join(self.get_parameter('out_dir').value, name)
        os.makedirs(self.out, exist_ok=True)
        sx, sy, syaw = self.get_parameter('spawn').value
        self.spawn = (float(sx), float(sy), float(syaw))

        self.c_fb = Csv(os.path.join(self.out, 'feedback.csv'),
                        ['t', 'goal', 'x', 'y', 'distance_remaining', 'navigation_time',
                         'estimated_time_remaining', 'number_of_recoveries'])
        self.c_amcl = Csv(os.path.join(self.out, 'amcl.csv'),
                          ['t', 'x', 'y', 'yaw', 'var_x', 'var_y', 'var_yaw', 'err_cm', 'err_yaw_deg'])
        self.c_loc = Csv(os.path.join(self.out, 'loc.csv'),
                         ['t', 'x_tf', 'y_tf', 'yaw_tf', 'x_gt', 'y_gt', 'yaw_gt', 'err_cm', 'err_yaw_deg'])
        self.c_gt = Csv(os.path.join(self.out, 'ground_truth.csv'),
                        ['t', 'x_world', 'y_world', 'yaw_world', 'x_map', 'y_map', 'yaw_map', 'v', 'w'])
        self.c_cmd = Csv(os.path.join(self.out, 'cmd_vel.csv'), ['t', 'topic', 'v', 'w'])
        self.c_bt = Csv(os.path.join(self.out, 'bt_log.csv'),
                        ['t', 't_event', 'node_name', 'previous_status', 'current_status'])
        self.c_ev = Csv(os.path.join(self.out, 'events.csv'), ['t', 'goal', 'event', 'detail'])
        self.f_plans = open(os.path.join(self.out, 'plans.jsonl'), 'w')
        self.csvs = [self.c_fb, self.c_amcl, self.c_loc, self.c_gt, self.c_cmd, self.c_bt, self.c_ev]

        self.lock = threading.Lock()
        self.gt = None          # (t, x_map, y_map, yaw_map)
        self.gt_hist = deque(maxlen=500)   # ~10 s ground truth de tra theo thoi diem
        self.loc = None         # (t, x, y, yaw) tu TF map->base_footprint
        self.amcl = None        # (t, x, y, yaw)
        self.goal = ''
        self.leg = None         # thong ke cua goal dang chay
        self.last_fb = None

        reliable = QoSProfile(depth=50, reliability=ReliabilityPolicy.RELIABLE,
                              history=HistoryPolicy.KEEP_LAST)
        self.create_subscription(PoseWithCovarianceStamped, 'amcl_pose', self.on_amcl, reliable)
        self.create_subscription(Odometry, 'ground_truth', self.on_gt, 50)
        self.create_subscription(Twist, 'cmd_vel_nav', lambda m: self.on_cmd('cmd_vel_nav', m), 50)
        self.create_subscription(Twist, 'cmd_vel', lambda m: self.on_cmd('cmd_vel', m), 50)
        self.create_subscription(Path, 'plan', self.on_plan, 10)
        self.create_subscription(BehaviorTreeLog, 'behavior_tree_log', self.on_bt, 100)
        self.nav = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.spawn_cli = self.create_client(SpawnEntity, 'spawn_entity')
        self.drop_key = self.get_parameter('drop_on_goal').value
        self.dropped = False
        self.cur_key = ''
        self.tf_buf = Buffer()
        self.tf_lis = TransformListener(self.tf_buf, self)
        self.create_timer(0.1, self.on_loc_timer)

    # ------------------------------------------------------------ subscriber --
    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_amcl(self, m):
        p = m.pose.pose
        c = m.pose.covariance
        yaw = yaw_of(p.orientation)
        t = stamp_s(m.header.stamp)
        g = self.gt_at(t)
        err = (100 * math.hypot(p.position.x - g[1], p.position.y - g[2]),
               math.degrees(wrap(yaw - g[3]))) if g else ('', '')
        self.c_amcl.row(t, p.position.x, p.position.y, yaw, c[0], c[7], c[35], *err)
        with self.lock:
            self.amcl = (t, p.position.x, p.position.y, yaw)

    def gt_at(self, t):
        """Ground truth gan thoi diem t nhat (lech toi da 0,05 s), hoac None."""
        with self.lock:
            hist = list(self.gt_hist)
        if not hist:
            return None
        g = min(hist, key=lambda r: abs(r[0] - t))
        return g if abs(g[0] - t) <= 0.05 else None

    def on_loc_timer(self):
        try:
            tf = self.tf_buf.lookup_transform('map', 'base_footprint', Time())
        except Exception:  # noqa: BLE001 - chua co TF thi bo qua
            return
        t = stamp_s(tf.header.stamp)
        x, y = tf.transform.translation.x, tf.transform.translation.y
        yaw = yaw_of(tf.transform.rotation)
        g = self.gt_at(t)
        if g is None:
            return
        e = math.hypot(x - g[1], y - g[2])
        ey = math.degrees(wrap(yaw - g[3]))
        self.c_loc.row(t, x, y, yaw, g[1], g[2], g[3], 100 * e, ey)
        with self.lock:
            self.loc = (t, x, y, yaw, e, ey)
            if self.leg is not None:
                self.leg['loc_err_max'] = max(self.leg['loc_err_max'], e)

    def on_gt(self, m):
        p = m.pose.pose
        xw, yw, yaww = p.position.x, p.position.y, yaw_of(p.orientation)
        sx, sy, syaw = self.spawn
        dx, dy = xw - sx, yw - sy
        c, s = math.cos(syaw), math.sin(syaw)
        xm, ym, yawm = c * dx + s * dy, -s * dx + c * dy, wrap(yaww - syaw)
        t = stamp_s(m.header.stamp)
        self.c_gt.row(t, xw, yw, yaww, xm, ym, yawm, m.twist.twist.linear.x, m.twist.twist.angular.z)
        with self.lock:
            prev = self.gt
            self.gt = (t, xm, ym, yawm)
            self.gt_hist.append(self.gt)
            if self.leg is not None and prev is not None:
                self.leg['path_len'] += math.hypot(xm - prev[1], ym - prev[2])
            drop = (self.leg is not None and not self.dropped and self.cur_key == self.drop_key
                    and xm >= self.get_parameter('drop_trigger_x').value)
            if drop:
                self.dropped = True
        if drop:
            self.drop_obstacle(xm, ym)

    def drop_obstacle(self, rx, ry):
        mx, my = self.get_parameter('drop_xy').value
        size = self.get_parameter('drop_size').value
        sx, sy, syaw = self.spawn
        c, s = math.cos(syaw), math.sin(syaw)
        req = SpawnEntity.Request()
        req.name = 'wt07_dropped_box'
        req.xml = BOX_SDF.format(name=req.name, s=size)
        req.initial_pose.position.x = sx + c * mx - s * my
        req.initial_pose.position.y = sy + s * mx + c * my
        req.initial_pose.position.z = 0.25
        req.reference_frame = 'world'
        if not self.spawn_cli.service_is_ready():
            self.event('drop_obstacle_FAILED', 'khong co service /spawn_entity')
            return
        fut = self.spawn_cli.call_async(req)
        fut.add_done_callback(lambda f: self.event(
            'drop_obstacle_result', f'success={f.result().success} msg={f.result().status_message}'))
        self.event('drop_obstacle', f'robot_map=({rx:.2f},{ry:.2f}) hop_map=({mx},{my}) size={size}')

    def on_cmd(self, topic, m):
        self.c_cmd.row(self.now(), topic, m.linear.x, m.angular.z)
        if topic == 'cmd_vel' and self.leg is not None:
            with self.lock:
                self.leg['v_max'] = max(self.leg['v_max'], abs(m.linear.x))

    def on_plan(self, m):
        pts = [(ps.pose.position.x, ps.pose.position.y) for ps in m.poses]
        length = sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(pts, pts[1:]))
        rec = {'t': stamp_s(m.header.stamp) or self.now(), 'goal': self.goal, 'n': len(pts),
               'length': round(length, 4),
               'pts': [[round(x, 3), round(y, 3)] for x, y in pts[::4] + pts[-1:]]}
        self.f_plans.write(json.dumps(rec) + '\n')
        if self.leg is not None:
            with self.lock:
                self.leg['n_plans'] += 1
                if self.leg['first_plan_len'] is None:
                    self.leg['first_plan_len'] = length

    def on_bt(self, m):
        t = stamp_s(m.timestamp)
        for ev in m.event_log:
            self.c_bt.row(t, stamp_s(ev.timestamp), ev.node_name, ev.previous_status, ev.current_status)

    # ------------------------------------------------------------ nhiem vu --
    def event(self, ev, detail=''):
        self.c_ev.row(self.now(), self.goal, ev, detail)
        self.get_logger().info(f'[{self.goal}] {ev} {detail}')

    def wait_future(self, fut, timeout):
        t0 = time.monotonic()
        while rclpy.ok() and not fut.done():
            if time.monotonic() - t0 > timeout:
                return False
            time.sleep(0.05)
        return fut.done()

    def run_goal(self, key):
        name, gx, gy, gyaw_deg = GOALS[key]
        self.goal = name
        self.cur_key = key
        gyaw = math.radians(gyaw_deg)
        msg = NavigateToPose.Goal()
        ps = PoseStamped()
        ps.header.frame_id = 'map'
        ps.header.stamp = self.get_clock().now().to_msg()
        ps.pose.position.x, ps.pose.position.y = gx, gy
        ps.pose.orientation.z, ps.pose.orientation.w = math.sin(gyaw / 2), math.cos(gyaw / 2)
        msg.pose = ps

        with self.lock:
            start = self.gt
            self.leg = dict(path_len=0.0, loc_err_max=0.0, v_max=0.0, n_plans=0, first_plan_len=None)
        t0 = self.now()
        self.event('send_goal', f'x={gx} y={gy} yaw_deg={gyaw_deg}')

        def on_fb(fb_msg):
            f = fb_msg.feedback
            self.last_fb = f
            self.c_fb.row(self.now(), name, f.current_pose.pose.position.x, f.current_pose.pose.position.y,
                          f.distance_remaining, stamp_s(f.navigation_time),
                          stamp_s(f.estimated_time_remaining), f.number_of_recoveries)

        self.last_fb = None
        gfut = self.nav.send_goal_async(msg, feedback_callback=on_fb)
        if not self.wait_future(gfut, 10.0) or not gfut.result().accepted:
            self.event('rejected')
            status = 'REJECTED'
        else:
            handle = gfut.result()
            self.event('accepted')
            rfut = handle.get_result_async()
            timeout = self.get_parameter('goal_timeout').value
            ok = False
            while rclpy.ok():
                if rfut.done():
                    ok = True
                    break
                if self.now() - t0 > timeout:
                    break
                time.sleep(0.05)
            if not ok:
                self.event('timeout_cancel', f'{timeout} s')
                cfut = handle.cancel_goal_async()
                self.wait_future(cfut, 5.0)
                self.wait_future(rfut, 10.0)
            status = STATUS.get(rfut.result().status, str(rfut.result().status)) if rfut.done() else 'TIMEOUT'
        t1 = self.now()
        self.event('result', status)

        # Dung yen mot chut roi moi do sai so cuoi (robot da dung, AMCL da cap nhat xong)
        pause = self.get_parameter('pause').value
        t_end = time.monotonic() + pause
        while rclpy.ok() and time.monotonic() < t_end:
            time.sleep(0.05)

        with self.lock:
            leg, gt, loc = self.leg, self.gt, self.loc
            self.leg = None
        row = dict(goal=name, key=key, goal_x=gx, goal_y=gy, goal_yaw_deg=gyaw_deg, status=status,
                   duration_s=round(t1 - t0, 2), path_len_m=round(leg['path_len'], 3),
                   straight_m=round(math.hypot(gx - start[1], gy - start[2]), 3) if start else '',
                   first_plan_len_m=round(leg['first_plan_len'], 3) if leg['first_plan_len'] else '',
                   n_plans=leg['n_plans'], v_max=round(leg['v_max'], 3),
                   recoveries=self.last_fb.number_of_recoveries if self.last_fb else '',
                   loc_err_max_cm=round(100 * leg['loc_err_max'], 1))
        if gt:
            row['final_pos_err_cm'] = round(100 * math.hypot(gt[1] - gx, gt[2] - gy), 1)
            row['final_yaw_err_deg'] = round(math.degrees(wrap(gt[3] - gyaw)), 2)
        if loc:
            row['final_loc_err_cm'] = round(100 * loc[4], 1)
            row['final_loc_yaw_err_deg'] = round(loc[5], 2)
        for c in self.csvs:
            c.flush()
        self.f_plans.flush()
        return row

    def run(self):
        self.get_logger().info('Doi action server /navigate_to_pose (bt_navigator active)...')
        while rclpy.ok() and not self.nav.wait_for_server(timeout_sec=2.0):
            self.get_logger().info('  ... chua co, doi tiep')
        t0 = time.monotonic()
        while rclpy.ok() and (self.gt is None or self.amcl is None) and time.monotonic() - t0 < 15.0:
            time.sleep(0.1)
        if self.amcl is None:
            self.get_logger().warn('Chua nhan /amcl_pose (AMCL chua cap nhat) - van tiep tuc')
        rows = []
        for key in self.get_parameter('goals').value:
            if key not in GOALS:
                self.get_logger().error(f'Bo qua goal la: {key}')
                continue
            row = self.run_goal(key)
            rows.append(row)
            self.get_logger().info('  -> ' + ', '.join(f'{k}={v}' for k, v in row.items()))
            self.write_summary(rows)
        self.get_logger().info(f'XONG. Du lieu o {self.out}')

    def write_summary(self, rows):
        keys = []
        for r in rows:
            keys += [k for k in r if k not in keys]
        with open(os.path.join(self.out, 'goals.csv'), 'w', newline='') as f:
            w = csv.DictWriter(f, fieldnames=keys)
            w.writeheader()
            w.writerows(rows)

    def close(self):
        for c in self.csvs:
            c.close()
        self.f_plans.close()


def main():
    rclpy.init()
    node = NavMission()
    ex = MultiThreadedExecutor(num_threads=4)
    ex.add_node(node)
    spin = threading.Thread(target=ex.spin, daemon=True)
    spin.start()
    try:
        node.run()
    except KeyboardInterrupt:
        pass
    finally:
        node.close()
        ex.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
