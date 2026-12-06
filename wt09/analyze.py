#!/usr/bin/env python3
"""Summarize stamped motion samples and plot measured controller response."""

import argparse
from bisect import bisect_left
import csv
from math import atan2, cos, degrees, hypot, sin, sqrt
from pathlib import Path
from statistics import mean

from measure_motion import CASES


def read(directory, name):
    with (directory / f'{name}.csv').open() as stream:
        return list(csv.DictReader(stream))


def select(rows, case, start, end):
    return [row for row in rows if row['case'] == case and start <= float(row['t']) <= end]


def avg(rows, key):
    return mean(float(row[key]) for row in rows)


def wrap(angle):
    return atan2(sin(angle), cos(angle))


def pose(row):
    return tuple(float(row[key]) for key in ('x', 'y', 'yaw'))


def local(first, current):
    x0, y0, a0 = first
    x, y, a = current
    dx, dy = x - x0, y - y0
    return cos(a0) * dx + sin(a0) * dy, -sin(a0) * dx + cos(a0) * dy, wrap(a - a0)


def matched(odom, gt):
    gt = sorted(gt, key=lambda row: float(row['t']))
    times = [float(row['t']) for row in gt]
    for row in odom:
        t = float(row['t'])
        i = bisect_left(times, t)
        if i == 0 or i >= len(gt) or times[i] - times[i - 1] > 0.06:
            continue
        a, b = gt[i - 1], gt[i]
        x, y, yaw0 = pose(a)
        x1, y1, yaw1 = pose(b)
        f = (t - times[i - 1]) / (times[i] - times[i - 1])
        yield pose(row), (x + f * (x1 - x), y + f * (y1 - y), wrap(yaw0 + f * wrap(yaw1 - yaw0)))


def summarize(directory, legacy=False):
    events, wheels, odom, gt = (read(directory, name) for name in ('events', 'joints', 'odom', 'gt'))
    cases = CASES[1:2] if legacy else CASES
    results = []
    for case, v, omega in cases:
        start = next(float(r['t']) for r in events if r['case'] == case and r['event'] == 'start')
        stop = next(float(r['t']) for r in events if r['case'] == case and
                    r['event'] == 'measurement_end')
        lo, hi = start + 0.9, stop - 0.15
        j, o, g = (select(source, case, lo, hi) for source in (wheels, odom, gt))
        if min(len(j), len(o), len(g)) < 10:
            raise ValueError(f'Insufficient feedback samples in {case}')
        aligned = list(matched(o, select(gt, case, lo - 0.06, hi + 0.06)))
        if len(aligned) < 10:
            raise ValueError(f'Insufficient timestamp matches in {case}')
        left = (v - omega * 0.35 / 2) / 0.05
        right = (v + omega * 0.35 / 2) / 0.05
        ml, mr = avg(j, 'left'), avg(j, 'right')
        o0, g0 = aligned[0]
        err_xy = []
        for op, gp in aligned:
            a = local(o0, op)
            b = local(g0, gp)
            err_xy.append(hypot(a[0] - b[0], a[1] - b[1]))
        results.append({
            'case': case, 'v_cmd': v, 'omega_cmd': omega, 'window_start_s': lo,
            'window_end_s': hi, 'joint_samples': len(j), 'odom_samples': len(o), 'gt_samples': len(g),
            'aligned_pose_pairs': len(aligned),
            'left_expected': left, 'right_expected': right, 'left_measured': ml, 'right_measured': mr,
            'left_abs_err': abs(ml - left), 'right_abs_err': abs(mr - right),
            'left_rel_pct': 100 * abs(ml - left) / abs(left) if left else '',
            'right_rel_pct': 100 * abs(mr - right) / abs(right) if right else '',
            'odom_v': avg(o, 'vx'), 'odom_w': avg(o, 'omega'),
            'gt_body_v': mean(cos(float(r['yaw'])) * float(r['vx']) +
                              sin(float(r['yaw'])) * float(r['vy']) for r in g),
            'gt_w': avg(g, 'omega'),
            'odom_yaw_change_deg': degrees(wrap(aligned[-1][0][2] - o0[2])),
            'gt_yaw_change_deg': degrees(wrap(aligned[-1][1][2] - g0[2])),
            'pose_xy_rmse_m': sqrt(mean(error**2 for error in err_xy)),
        })
    with (directory / 'summary.csv').open('w', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=results[0].keys())
        writer.writeheader()
        writer.writerows(results)
    for row in results:
        print(f"{row['case']}: wheels {row['left_measured']:+.4f}, {row['right_measured']:+.4f}, "
              f"odom v {row['odom_v']:+.4f}, ground truth body v {row['gt_body_v']:+.4f}")
    return results


def confirmed_time(rows, t0, predicate):
    for i, row in enumerate(rows):
        t = float(row['t'])
        if t > t0 and i + 4 < len(rows) and all(predicate(r) for r in rows[i:i + 5]):
            return t - t0
    raise ValueError('Timeout threshold was not sustained for five consecutive samples')


def timeout_plot(directory, plot_file):
    import matplotlib.pyplot as plt

    events = read(directory, 'events')
    marker = next(float(r['t']) for r in events if r['case'] == 'timeout' and
                  r['event'] == 'ceased_sending')
    source = {name: select(read(directory, name), 'timeout', marker - 0.6, marker + 1.6)
              for name in ('input', 'limited', 'joints', 'gt')}
    t0 = float(source['input'][-1]['t'])
    limited = source['limited']
    joints = source['joints']
    gt = source['gt']
    speed = lambda r: hypot(float(r['vx']), float(r['vy']))
    report = {
        'last_input_sim_s': t0,
        'limited_deceleration_s': confirmed_time(limited, t0, lambda r: float(r['v']) < 0.299),
        'limited_zero_s': confirmed_time(limited, t0, lambda r: abs(float(r['v'])) < 0.001),
        'wheel_below_0_05_rad_s': confirmed_time(
            joints, t0, lambda r: max(abs(float(r[k])) for k in ('left', 'right')) < 0.05),
        'ground_truth_below_0_01_m_s': confirmed_time(gt, t0, lambda r: speed(r) < 0.01),
    }
    with (directory / 'timeout_summary.csv').open('w', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=report.keys())
        writer.writeheader()
        writer.writerow(report)
    print(report)

    fig, (top, bottom) = plt.subplots(2, 1, sharex=True, figsize=(8, 5.4))
    relative = lambda rows: [float(r['t']) - t0 for r in rows]
    top.plot(relative(source['input']), [float(r['v']) for r in source['input']],
             '.', label='Lệnh Twist đã nhận')
    top.plot(relative(limited), [float(r['v']) for r in limited], label='Lệnh sau giới hạn')
    top.plot(relative(gt), [speed(r) for r in gt], label='Tốc độ thực trong Gazebo')
    for key, label, style in [('left', 'Bánh trái', '-'), ('right', 'Bánh phải', '--')]:
        bottom.plot(relative(joints), [float(r[key]) for r in joints], style, label=label)
    for axis in (top, bottom):
        axis.axvline(0.5, color='gray', linestyle=':', label='Timeout cấu hình 0,5 s')
        axis.grid(alpha=0.2)
        axis.legend(fontsize=8)
    top.set_ylabel('Vận tốc (m/s)')
    bottom.set_ylabel('Vận tốc bánh (rad/s)')
    bottom.set_xlabel('Thời gian mô phỏng sau lệnh cuối (s)')
    fig.tight_layout()
    fig.savefig(plot_file, dpi=180)
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('directory', type=Path)
    parser.add_argument('--legacy', action='store_true')
    parser.add_argument('--plot', type=Path)
    args = parser.parse_args()
    summarize(args.directory, args.legacy)
    if args.plot:
        timeout_plot(args.directory, args.plot)


if __name__ == '__main__':
    main()
