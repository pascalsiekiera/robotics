#!/usr/bin/env python3
"""Task 2b: figure and table of the policy runs on the real robot (q_policy_robot.py).

For every run (rosbag + JSON log of q_policy_robot.py):
    estimated path    robot pose from the bag, AMCL map -> odom (from /amcl_pose, as in
                      plot_lab_run.py) composed with the odometry, between the start of the first
                      and the end of the last action
    policy route      the cell centres the greedy policy visited (cells of the log), i.e. the
                      "planned path" of the policy
    deviation         distance of every estimated pose to the policy route, mean and maximum
Table: actions, minimum number of actions from the start state (breadth-first search on the grid
world), time, result, cell at the end.

A run can carry a note as 4th field (bag:log:name:note), shown in the title (failed attempts).
--delay BAG:LOG:STEP: second figure with commanded and measured angular velocity (/cmd_vel,
/odom twist) during one action, to show the delay of the commands over Wi-Fi.

Runs in Humble (rosbag2_py). Example:
    python3 plot_q_runs.py ~/mp2_bags/q_start1c:data/task2b/policy_start1_20261209_091745.json:start1 \\
        ~/mp2_bags/q_start2c:data/task2b/policy_start2_20261209_093223.json:start2 \\
        ~/mp2_bags/q_start3:data/task2b/policy_start3_20261209_093641.json:start3
"""
import argparse
import json
import os
import sys

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
import yaml  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from plot_lab_run import PoseEstimate, map_odom_from_amcl, read_bag  # noqa: E402
from qlearning_grid import DIRS, GridWorld, MP2, draw_map  # noqa: E402


def distance_to_polyline(points, line):
    """Distance of every point (N, 2) to the polyline (M, 2)."""
    if len(line) == 1:
        return np.linalg.norm(points - line[0], axis=1)
    d = np.full(len(points), np.inf)
    for a, b in zip(line[:-1], line[1:]):
        ab = b - a
        t = np.clip(((points - a) @ ab) / max(ab @ ab, 1e-12), 0, 1)
        d = np.minimum(d, np.linalg.norm(points - (a + t[:, None] * ab), axis=1))
    return d


def plot_delay(bag_dir, log_file, step, path):
    """Commanded (/cmd_vel) and measured (/odom) angular velocity during one action."""
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
    with open(log_file) as f:
        st = json.load(f)['steps'][int(step) - 1]
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=os.path.expanduser(bag_dir), storage_id='sqlite3'),
                rosbag2_py.ConverterOptions('cdr', 'cdr'))
    types = {t.name: get_message(t.type) for t in reader.get_all_topics_and_types()}
    reader.set_filter(rosbag2_py.StorageFilter(topics=['/cmd_vel', '/odom']))
    cmd, odom = [], []
    while reader.has_next():
        topic, raw, t = reader.read_next()
        t = t * 1e-9 - st['t_start']
        if -2 < t < st['t_end'] - st['t_start'] + 1:
            m = deserialize_message(raw, types[topic])
            if topic == '/cmd_vel':
                cmd.append((t, m.angular.z, m.linear.x))
            else:
                odom.append((t, m.twist.twist.angular.z, m.twist.twist.linear.x))
    cmd, odom = np.array(cmd), np.array(odom)
    fig, ax = plt.subplots(figsize=(10, 3.6))
    ax.step(cmd[:, 0], cmd[:, 1], where='post', color='tab:red', label='commanded (/cmd_vel)')
    ax.plot(odom[:, 0], odom[:, 1], color='tab:blue', label='measured (/odom, received)')
    ax.set(xlabel=f'time since the start of action {step} ({st["action"]}) [s]',
           ylabel='angular velocity [rad/s]',
           title='first controller (continuous P-controller): the robot follows the command 1-1.5 s late')
    ax.legend(loc='upper right', fontsize=8)
    ax.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(path, dpi=130)
    print(f'saved {path}')


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('runs', nargs='+', help='bag:log:name[:note]')
    p.add_argument('--delay', help='bag:log:step -> <out>_delay.png')
    p.add_argument('--config', default=os.path.join(MP2, 'config', 'qlearning.yaml'))
    p.add_argument('--out', default=os.path.join(MP2, 'figures', 'task2b_robot_runs.png'))
    args = p.parse_args()
    with open(args.config) as f:
        world = GridWorld(yaml.safe_load(f))

    fig, axes = plt.subplots(1, len(args.runs), figsize=(6 * len(args.runs), 6.3))
    axes = np.atleast_1d(axes)
    rows = []
    for ax, run in zip(axes, args.runs):
        bag_dir, log_file, name, *note = run.split(':')
        with open(log_file) as f:
            log = json.load(f)
        steps = log['steps']
        bag = read_bag(os.path.expanduser(bag_dir))
        pose = PoseEstimate(bag['odom'], map_odom_from_amcl(bag['amcl'], bag['odom']))
        t = np.arange(steps[0]['t_start'], steps[-1]['t_end'], 0.1)
        xy = pose(t)[:, :2]
        cells = [tuple(steps[0]['state'][:2])]
        for s in steps:
            c = tuple(s['measured_next'][:2])
            if c != cells[-1]:
                cells.append(c)
        route = np.array([world.centre(*c) for c in cells])
        dev = distance_to_polyline(xy, route)
        start = tuple(steps[0]['state'])
        end_cell = cells[-1]
        reached = end_cell == world.goal
        rows.append((name, start, len(steps), world.min_dist[start], steps[-1]['t_end'] - steps[0]['t_start'],
                     log['result'], end_cell, reached, dev.mean(), dev.max()))

        draw_map(ax, world)
        ax.plot(route[:, 0], route[:, 1], '--o', color='tab:red', lw=1.8, ms=5, label='policy route (cell centres)')
        ax.plot(xy[:, 0], xy[:, 1], color='tab:green', lw=2, label='estimated path (AMCL)')
        sx, sy = steps[0]['pose_before'][:2]   # after the alignment to the start heading
        dx, dy = DIRS[start[2]]
        ax.arrow(sx - 0.25 * dx, sy - 0.25 * dy, 0.4 * dx, 0.4 * dy, width=0.07, color='tab:red')
        ax.plot(xy[-1, 0], xy[-1, 1], 'X', color='k', ms=9, label='end')
        if note:
            ax.set_title(f'{name}: {note[0]}\n{len(steps)} actions, result: {log["result"]}, '
                         f'end in cell {end_cell}', fontsize=10)
            continue
        ax.set_title(f'{name}: {len(steps)} actions (shortest possible: {world.min_dist[start]}), '
                     f'{steps[-1]["t_end"] - steps[0]["t_start"]:.0f} s\n'
                     f'deviation mean {100 * dev.mean():.0f} cm, max {100 * dev.max():.0f} cm')
    axes[0].legend(loc='lower left', fontsize=7)
    fig.tight_layout()
    fig.savefig(args.out, dpi=130)
    print(f'saved {args.out}')
    if args.delay:
        plot_delay(*args.delay.split(':'), args.out.replace('.png', '_delay.png'))
    print(f'{"run":8s} {"start":12s} {"actions":>7s} {"min":>4s} {"time s":>7s} {"result":12s} '
          f'{"end cell":9s} {"goal":5s} {"dev mean":>8s} {"dev max":>8s}')
    for name, start, n, nmin, dur, result, end, reached, dmean, dmax in rows:
        print(f'{name:8s} {str(start):12s} {n:7d} {nmin:4d} {dur:7.0f} {result:12s} {str(end):9s} '
              f'{str(reached):5s} {100 * dmean:6.0f} cm {100 * dmax:5.0f} cm')


if __name__ == '__main__':
    main()
