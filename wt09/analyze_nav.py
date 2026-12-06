#!/usr/bin/env python3
"""Compare two measured obstacle missions and render their ground-truth paths."""

import argparse
import csv
from pathlib import Path
from statistics import mean


def load(run, filename):
    with (run / filename).open() as source:
        return list(csv.DictReader(source))


def compare(previous, current, basic):
    old = {row['key']: row for row in load(previous, 'goals.csv')}
    new = load(current, 'goals.csv')
    print('Goal  Week 7    Week 9     Sim s (7/9)    Recoveries (7/9)  Final offset cm (7/9)')
    for row in new:
        key = row['key']
        before = old[key]
        print(f"{key:4}  {before['status']:9} {row['status']:9} "
              f"{before['duration_s']:>5}/{row['duration_s']:<6} "
              f"{before['recoveries']:>5}/{row['recoveries']:<8} "
              f"{before['final_pos_err_cm']:>5}/{row['final_pos_err_cm']:<6}")
    for name, run in [('Week 7', previous), ('Week 9 obstacle', current), ('Week 9 basic', basic)]:
        if run is None:
            continue
        errors = [float(row['err_cm']) for row in load(run, 'loc.csv') if row['err_cm']]
        if errors:
            print(f'{name}: {len(errors)} aligned localization samples, '
                  f'mean {mean(errors):.2f} cm, max {max(errors):.2f} cm')


def plot(previous, current, map_file, output):
    import matplotlib.pyplot as plt
    from PIL import Image
    import yaml

    config = yaml.safe_load(map_file.read_text())
    image = Image.open(map_file.parent / config['image'])
    x, y, heading = config['origin']
    if heading != 0:
        raise ValueError('This plotting helper expects the Week 5 map with zero origin yaw.')
    cell = config['resolution']
    fig, ax = plt.subplots(figsize=(8.5, 5.5))
    ax.imshow(image, cmap='gray', extent=(x, x + image.width * cell, y, y + image.height * cell),
              vmin=0, vmax=255)
    for run, name, color, style in [
        (previous, 'Tuần 7 · Legacy', '#a15808', '--'),
        (current, 'Tuần 9 · ros2_control', '#005bbb', '-'),
    ]:
        coords = load(run, 'ground_truth.csv')
        ax.plot([float(row['x_map']) for row in coords], [float(row['y_map']) for row in coords],
                linestyle=style, color=color, linewidth=1.6, label=name)
    for row in load(current, 'goals.csv'):
        gx, gy = float(row['goal_x']), float(row['goal_y'])
        ax.scatter(gx, gy, marker='x' if row['key'] == 'F' else 'o',
                   color='#942428', s=33, zorder=4)
        ax.annotate(row['key'], (gx, gy), xytext=(5, 5), textcoords='offset points',
                    fontsize=10, fontweight='bold')
    ax.set(xlabel='x trong map (m)', ylabel='y trong map (m)', aspect='equal')
    ax.legend(loc='upper center', ncol=2, bbox_to_anchor=(0.5, -0.14))
    fig.tight_layout()
    fig.savefig(output, dpi=180)
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('previous', type=Path)
    parser.add_argument('current', type=Path)
    parser.add_argument('--basic', type=Path)
    parser.add_argument('--map', type=Path)
    parser.add_argument('--plot', type=Path)
    args = parser.parse_args()
    compare(args.previous, args.current, args.basic)
    if args.plot:
        if not args.map:
            parser.error('--plot requires --map')
        plot(args.previous, args.current, args.map, args.plot)


if __name__ == '__main__':
    main()
