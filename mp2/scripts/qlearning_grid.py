#!/usr/bin/env python3
"""Task 2b: tabular Q-learning in a grid world built from the map of Mini-Project 1.

Grid world (config/qlearning.yaml):
    state   (i, j, h): grid cell (column i, row j) and heading h (0 = east, 1 = north, 2 = west,
            3 = south), 5 x 5 x 4 = 100 states, of which the blocked cells are never visited
    actions 0 forward  move to the neighbouring cell in direction h
            1 left     h + 1 (turn 90 deg counter-clockwise)
            2 right    h - 1
            3 stay
    rewards goal +100 (episode ends), every action -1, forward into a blocked cell or out of the
            grid -10 (robot stays); at most 50 actions per episode
    A cell is blocked if an occupied map cell is closer than 0.25 m to its centre (the robot stands
    at the centre). Forward between two free cells is allowed only if the straight segment between
    their centres keeps 0.20 m from occupied map cells (the robot drives this segment).
    Unknown map cells count as free (unknown speckles inside the room, as in Task 2a).

Q-learning: Q(s,a) <- Q(s,a) + alpha [r + gamma max_a' Q(s',a') - Q(s,a)] (no bootstrap at the
goal), epsilon-greedy exploration with epsilon decaying linearly over the episodes. Every episode
starts in a random free cell (not the goal) with a random heading. Q starts at 0.

Measured per episode (mean over the seeds):
    mean max_a Q(s,a) over all states           (progress of the Q-function)
    number of actions until the goal or the limit
    share of states from which the greedy policy reaches the goal, and with the minimum number of
    actions (minimum from a breadth-first search over the grid world)

Output (default mp2/data/task2b, mp2/figures):
    q_<variant>.npz              Q-table of seed 0 and the grid (used by q_policy_robot.py)
    task2b_progress.png          the three curves for all variants
    task2b_policy_<variant>.png  greedy action per state on the map, one panel per heading
    task2b_grid.png              grid with cell indices and centres, robot start poses (lab)
    task2b_q_over_time_<variant>.png  Q(s, a) over the episodes for the states of robot run start1
    task2b_qtable_<variant>.png  whole Q-table after 50, 200, 500, 2000 episodes (heat maps)
    qtable_<variant>_seed0.csv   whole Q-table after 10, 50, 100, 200, 500, 1000, 2000 episodes

Example:
    python3 qlearning_grid.py              # all variants of the config
    python3 qlearning_grid.py --variants base --episodes 500
"""
import argparse
import os
from collections import deque

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
import yaml
from PIL import Image

HERE = os.path.dirname(os.path.abspath(__file__))
MP2 = os.path.dirname(HERE)
REPO = os.path.dirname(MP2)
HEADINGS = ['E', 'N', 'W', 'S']
DIRS = [(1, 0), (0, 1), (-1, 0), (0, -1)]
ACTIONS = ['forward', 'left', 'right', 'stay']
SNAPSHOT_EVERY = 10                             # episodes between two saved Q-tables
TABLE_EPISODES = [10, 50, 100, 200, 500, 1000, 2000]   # Q-table CSV / heat maps


class GridWorld:
    def __init__(self, cfg):
        g = cfg['grid']
        self.n, self.cell = g['n'], g['cell']
        self.origin = np.array(g['origin'], dtype=float)
        with open(os.path.join(REPO, cfg['map'])) as f:
            m = yaml.safe_load(f)
        self.map_img = np.array(Image.open(os.path.join(REPO, os.path.dirname(cfg['map']), m['image'])))
        self.res, self.map_origin = m['resolution'], np.array(m['origin'][:2])
        self.occupied = self.map_img < 100
        self.free = np.array([[not self.near_obstacle(self.centre(i, j), g['clearance'])
                               for j in range(self.n)] for i in range(self.n)])
        self.goal_xy = (cfg['goal']['x'], cfg['goal']['y'])
        self.marker_xy = (cfg['marker']['x'], cfg['marker']['y'])
        self.goal = self.cell_of(cfg['goal']['x'], cfg['goal']['y'])
        self.marker = self.cell_of(cfg['marker']['x'], cfg['marker']['y'])
        assert self.free[self.goal], 'centre of the goal cell is blocked'
        # open[i, j, h]: forward from free cell (i, j) in heading h reaches a free cell
        self.open = np.zeros((self.n, self.n, 4), bool)
        for i, j in self.free_cells():
            for h, (di, dj) in enumerate(DIRS):
                k, l = i + di, j + dj
                if 0 <= k < self.n and 0 <= l < self.n and self.free[k, l]:
                    self.open[i, j, h] = self.segment_free(self.centre(i, j), self.centre(k, l),
                                                           g['path_clearance'])
        r = cfg['rewards']
        self.r_goal, self.r_step, self.r_wall = r['goal'], r['step'], r['wall']
        self.min_dist = self.min_actions()
        self.reachable = {st[:2] for st in self.min_dist} | {self.goal}

    def centre(self, i, j):
        return self.origin + (np.array([i, j]) + 0.5) * self.cell

    def cell_of(self, x, y):
        i, j = np.floor((np.array([x, y]) - self.origin) / self.cell).astype(int)
        return int(i), int(j)

    def near_obstacle(self, p, radius):
        h, w = self.occupied.shape
        c, r = ((p - self.map_origin) / self.res).astype(int)
        r = h - 1 - r
        k = int(round(radius / self.res))
        if not (k <= c < w - k and k <= r < h - k):
            return True
        return self.occupied[r - k:r + k + 1, c - k:c + k + 1].any()

    def segment_free(self, a, b, radius):
        steps = int(np.linalg.norm(b - a) / (self.res / 2)) + 1
        return not any(self.near_obstacle(a + t * (b - a), radius) for t in np.linspace(0, 1, steps))

    def free_cells(self):
        return [(i, j) for i in range(self.n) for j in range(self.n) if self.free[i, j]]

    def start_states(self):
        """Free cells except the goal, all headings; only cells connected to the goal."""
        return list(self.min_dist)

    def step(self, s, a):
        """Returns next state, reward, done."""
        i, j, h = s
        if a == 0:
            if not self.open[i, j, h]:
                return s, self.r_wall, False
            i, j = i + DIRS[h][0], j + DIRS[h][1]
        elif a == 1:
            h = (h + 1) % 4
        elif a == 2:
            h = (h - 1) % 4
        if (i, j) == self.goal:
            return (i, j, h), self.r_goal, True
        return (i, j, h), self.r_step, False

    def min_actions(self):
        """Minimum number of actions to the goal from every state that can reach it (breadth-first
        search); free cells without a free segment to the goal are left out."""
        dist = {}
        for s in [(i, j, h) for i, j in self.free_cells() if (i, j) != self.goal for h in range(4)]:
            seen, queue = {s}, deque([(s, 0)])
            while queue:
                u, d = queue.popleft()
                for a in range(3):
                    v, _, done = self.step(u, a)
                    if done:
                        dist[s] = d + 1
                        queue.clear()
                        break
                    if v not in seen:
                        seen.add(v)
                        queue.append((v, d + 1))
        return dist


def greedy_rollout(world, q, s, max_steps):
    """Number of actions of the greedy policy from s to the goal, None if it does not get there."""
    for k in range(1, max_steps + 1):
        s, _, done = world.step(s, int(np.argmax(q[s])))
        if done:
            return k
    return None


def train(world, variant, episodes, max_steps, rng, min_dist):
    q = np.zeros((world.n, world.n, 4, len(ACTIONS)))
    starts = world.start_states()
    eps0, eps1 = variant['epsilon']
    alpha, gamma = variant['alpha'], variant['gamma']
    mask = np.zeros((world.n, world.n, 4), bool)
    for i, j in world.free_cells():
        mask[i, j, :] = True
    hist = {k: np.zeros(episodes) for k in ('mean_max_q', 'actions', 'reach', 'optimal')}
    snapshots = [q.copy()]      # Q-table after 0, 10, 20, ... episodes
    for e in range(episodes):
        eps = eps0 + (eps1 - eps0) * e / max(episodes - 1, 1)
        s = starts[rng.integers(len(starts))]
        for k in range(1, max_steps + 1):
            a = int(rng.integers(len(ACTIONS))) if rng.random() < eps else int(np.argmax(q[s]))
            s2, r, done = world.step(s, a)
            target = r if done else r + gamma * q[s2].max()
            q[s + (a,)] += alpha * (target - q[s + (a,)])
            s = s2
            if done:
                break
        hist['actions'][e] = k
        hist['mean_max_q'][e] = q.max(axis=3)[mask].mean()
        if e % 10 == 0 or e == episodes - 1:
            steps = [greedy_rollout(world, q, s0, max_steps) for s0 in starts]
            hist['reach'][e] = np.mean([n is not None for n in steps])
            hist['optimal'][e] = np.mean([n == min_dist[s0] for n, s0 in zip(steps, starts)])
        else:
            hist['reach'][e], hist['optimal'][e] = hist['reach'][e - 1], hist['optimal'][e - 1]
        if (e + 1) % SNAPSHOT_EVERY == 0:
            snapshots.append(q.copy())
    hist['q_snapshots'] = np.array(snapshots)
    return q, hist


def draw_map(ax, world):
    h, w = world.map_img.shape
    x0, y0 = world.map_origin
    ax.imshow(world.map_img, cmap='gray', vmin=0, vmax=255, origin='upper',
              extent=[x0, x0 + w * world.res, y0, y0 + h * world.res])
    n, c = world.n, world.cell
    ox, oy = world.origin
    for k in range(n + 1):
        ax.plot([ox + k * c] * 2, [oy, oy + n * c], color='tab:blue', lw=0.6)
        ax.plot([ox, ox + n * c], [oy + k * c] * 2, color='tab:blue', lw=0.6)
    for i in range(n):
        for j in range(n):
            if (i, j) not in world.reachable:
                ax.add_patch(plt.Rectangle((ox + i * c, oy + j * c), c, c, color='k', alpha=0.25))
    for cell, color, label in ((world.goal, 'tab:green', 'goal (WP4)'), (world.marker, 'tab:orange', 'cell of WP3')):
        ax.add_patch(plt.Rectangle((ox + cell[0] * c, oy + cell[1] * c), c, c, fill=False,
                                   ec=color, lw=2.5, label=label))
    ax.set_xlim(ox - 0.1, ox + n * c + 0.1)
    ax.set_ylim(oy - 0.1, oy + n * c + 0.1)
    ax.set_aspect('equal')


def plot_policy(world, q, name, path):
    fig, axes = plt.subplots(1, 4, figsize=(18, 5))
    for h, ax in enumerate(axes):
        draw_map(ax, world)
        for i, j in world.reachable:
            if (i, j) == world.goal:
                continue
            x, y = world.centre(i, j)
            a = int(np.argmax(q[i, j, h]))
            dx, dy = DIRS[h]
            if a == 0:
                ax.arrow(x - 0.3 * dx, y - 0.3 * dy, 0.45 * dx, 0.45 * dy, width=0.06, color='tab:red')
            elif a in (1, 2):
                ax.text(x, y, 'L' if a == 1 else 'R', ha='center', va='center', fontsize=14,
                        fontweight='bold', color='tab:purple')
            else:
                ax.plot(x, y, 's', color='tab:gray', ms=8)
            ax.text(x, y - 0.55, f'{q[i, j, h].max():.0f}', ha='center', fontsize=7, color='tab:blue')
        ax.set_title(f'heading {HEADINGS[h]}')
    axes[0].legend(loc='lower right', fontsize=7)
    fig.suptitle(f'Greedy policy, {name} (red arrow: forward, L/R: turn left/right, grey: stay; '
                 'number: max Q; shaded: blocked or not reachable)')
    fig.tight_layout()
    fig.savefig(path, dpi=130)
    plt.close(fig)


def plot_grid(world, starts, path):
    """Grid on the map for placing the robot: cell index (i, j), centre in map coordinates,
    start poses of the robot runs."""
    fig, ax = plt.subplots(figsize=(8, 8))
    draw_map(ax, world)
    for i in range(world.n):
        for j in range(world.n):
            x, y = world.centre(i, j)
            ax.text(x, y + 0.45, f'({i},{j})', ha='center', fontsize=10, fontweight='bold')
            ax.text(x, y - 0.6, f'{x:.2f}, {y:.2f}', ha='center', fontsize=7, color='tab:blue')
            ax.plot(x, y, '+', color='tab:blue', ms=8)
    for st in starts:
        x, y = world.centre(*st['cell'])
        dx, dy = DIRS[HEADINGS.index(st['heading'])]
        ax.arrow(x - 0.25 * dx, y - 0.25 * dy, 0.4 * dx, 0.4 * dy, width=0.07, color='tab:red')
        ax.text(x + 0.25, y + 0.15, st['tag'], color='tab:red', fontsize=9)
    ax.plot(world.goal_xy[0], world.goal_xy[1], '*', color='tab:green', ms=14, label='waypoint 4')
    ax.plot(world.marker_xy[0], world.marker_xy[1], '*', color='tab:orange', ms=14, label='waypoint 3')
    ax.text(1.4, 2.4, 'table', ha='center', va='center', fontsize=11, style='italic',
            bbox=dict(fc='white', ec='none', alpha=0.8))
    ax.set(xlabel='x [m] (map)', ylabel='y [m] (map)',
           title='Task 2b grid: cell (i, j), centre [m], robot start poses (red)')
    ax.legend(loc='upper right', fontsize=8)
    fig.tight_layout()
    fig.savefig(path, dpi=130)
    plt.close(fig)


def route_states(world, q, start):
    """States visited by the greedy policy from start (the route of a robot run)."""
    states = [start]
    for _ in range(50):
        s, _, done = world.step(states[-1], int(np.argmax(q[states[-1]])))
        if done:
            break
        states.append(s)
    return states


def plot_q_over_time(world, snapshots, states, name, path):
    """Q(s, a) of the four actions over the episodes, one panel per state of a route."""
    ep = np.arange(len(snapshots)) * SNAPSHOT_EVERY
    cols = min(len(states), 4)
    rows = -(-len(states) // cols)
    fig, axes = plt.subplots(rows, cols, figsize=(4.2 * cols, 3 * rows), sharex=True, sharey=True,
                             squeeze=False)
    for ax, st in zip(axes.flat, states):
        final = snapshots[-1][st]
        for a, color in zip(range(len(ACTIONS)), ('tab:red', 'tab:purple', 'tab:blue', 'tab:gray')):
            best = a == int(np.argmax(final))
            ax.plot(ep, snapshots[:, st[0], st[1], st[2], a], color=color, lw=2.2 if best else 1,
                    label=f'{ACTIONS[a]} ({final[a]:.1f})')
        ax.set_title(f'state ({st[0]},{st[1]}) {HEADINGS[st[2]]}', fontsize=10)
        ax.legend(fontsize=7, loc='lower right')
        ax.grid(alpha=0.3)
    for ax in axes.flat[len(states):]:
        ax.axis('off')
    for ax in axes[-1]:
        ax.set_xlabel('episode')
    for ax in axes[:, 0]:
        ax.set_ylabel('Q(s, a)')
    fig.suptitle(f'Q-values over the episodes along the route of robot run start1 ({name}, seed 0; '
                 'thick: greedy action, value after the last episode in brackets)')
    fig.tight_layout()
    fig.savefig(path, dpi=130)
    plt.close(fig)


def plot_qtable(world, snapshots, name, path):
    """The whole Q-table (rows: states, columns: actions) after several episodes, as heat maps."""
    states = world.start_states()
    shown = [e for e in (50, 200, 500, 2000) if e // SNAPSHOT_EVERY < len(snapshots)]
    fig, axes = plt.subplots(1, len(shown), figsize=(3.3 * len(shown), 15), sharey=True)
    vmax = snapshots[-1].max()
    for ax, e in zip(np.atleast_1d(axes), shown):
        table = np.array([snapshots[e // SNAPSHOT_EVERY][st] for st in states])
        ax.imshow(table, cmap='viridis', vmin=min(0, table.min()), vmax=vmax, aspect='auto')
        for r, row in enumerate(table):
            best = int(np.argmax(row))
            for c, v in enumerate(row):
                ax.text(c, r, f'{int(round(v))}', ha='center', va='center', fontsize=5.5,
                        color='white' if v < 0.6 * vmax else 'black',
                        fontweight='bold' if c == best else 'normal')
        ax.set_xticks(range(len(ACTIONS)), ACTIONS, rotation=45, fontsize=8)
        ax.set_title(f'after {e} episodes', fontsize=10)
    ax0 = np.atleast_1d(axes)[0]
    ax0.set_yticks(range(len(states)), [f'({i},{j}) {HEADINGS[h]}' for i, j, h in states], fontsize=6)
    fig.suptitle(f'Q-table ({name}, seed 0): state (cell, heading) x action; bold: greedy action')
    fig.tight_layout()
    fig.savefig(path, dpi=130)
    plt.close(fig)


def write_qtable_csv(world, snapshots, path):
    with open(path, 'w') as f:
        f.write('episode,i,j,heading,' + ','.join(ACTIONS) + ',greedy\n')
        for e in TABLE_EPISODES:
            if e // SNAPSHOT_EVERY >= len(snapshots):
                continue
            q = snapshots[e // SNAPSHOT_EVERY]
            for st in world.start_states():
                f.write(f'{e},{st[0]},{st[1]},{HEADINGS[st[2]]},'
                        + ','.join(f'{v:.2f}' for v in q[st]) + f',{ACTIONS[int(np.argmax(q[st]))]}\n')


def plot_progress(results, path):
    fig, axes = plt.subplots(1, 3, figsize=(16, 4.2))
    for name, hist in results.items():
        mean = {k: np.mean([h[k] for h in hist], axis=0) for k in hist[0]}
        x = np.arange(1, len(mean['actions']) + 1)
        line, = axes[0].plot(x, mean['mean_max_q'], label=name)
        kernel = np.ones(50) / 50
        axes[1].plot(x[49:], np.convolve(mean['actions'], kernel, 'valid'), color=line.get_color())
        axes[2].plot(x, 100 * mean['reach'], color=line.get_color(), ls='--')
        axes[2].plot(x, 100 * mean['optimal'], color=line.get_color())
    axes[0].set(xlabel='episode', ylabel=r'mean $\max_a Q(s,a)$', title='Q-function')
    axes[1].set(xlabel='episode', ylabel='actions per episode', title='episode length (moving mean 50)')
    axes[2].set(xlabel='episode', ylabel='% of start states',
                title='greedy policy: reaches goal (dashed), optimal (solid)')
    axes[0].legend()
    for ax in axes:
        ax.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(path, dpi=130)
    plt.close(fig)


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--config', default=os.path.join(MP2, 'config', 'qlearning.yaml'))
    p.add_argument('--variants', nargs='+', help='default: all of the config')
    p.add_argument('--episodes', type=int)
    p.add_argument('--out', default=os.path.join(MP2, 'data', 'task2b'))
    p.add_argument('--figures', default=os.path.join(MP2, 'figures'))
    args = p.parse_args()
    with open(args.config) as f:
        cfg = yaml.safe_load(f)
    episodes = args.episodes or cfg['episodes']
    world = GridWorld(cfg)
    min_dist = world.min_dist
    reachable = world.reachable - {world.goal}
    print('grid (row 0 at the bottom; G goal, M cell of waypoint 3, # blocked, x free but not reachable):')
    for j in reversed(range(world.n)):
        print('  ' + ''.join('G' if (i, j) == world.goal else 'M' if (i, j) == world.marker
                             else '.' if (i, j) in reachable else 'x' if world.free[i, j] else '#'
                             for i in range(world.n)))
    print(f'{len(world.free_cells())} free cells, {len(world.start_states())} start states, '
          f'minimum actions to the goal: mean {np.mean(list(min_dist.values())):.1f}, '
          f'max {max(min_dist.values())}')
    os.makedirs(args.out, exist_ok=True)
    plot_grid(world, cfg.get('robot_starts', []), os.path.join(args.figures, 'task2b_grid.png'))
    results = {}
    for name in args.variants or cfg['variants']:
        variant = cfg['variants'][name]
        results[name] = []
        for seed in range(cfg['seeds']):
            q, hist = train(world, variant, episodes, cfg['max_steps'], np.random.default_rng(seed),
                            min_dist)
            results[name].append(hist)
            if seed == 0:
                np.savez(os.path.join(args.out, f'q_{name}.npz'), q=q, free=world.free,
                         open=world.open, goal=world.goal, origin=world.origin, cell=world.cell,
                         **{f'hist_{k}': v for k, v in hist.items()})
                plot_policy(world, q, name, os.path.join(args.figures, f'task2b_policy_{name}.png'))
                snaps = hist['q_snapshots']
                write_qtable_csv(world, snaps, os.path.join(args.out, f'qtable_{name}_seed0.csv'))
                start = cfg['robot_starts'][0]
                start = tuple(start['cell']) + (HEADINGS.index(start['heading']),)
                plot_q_over_time(world, snaps, route_states(world, q, start), name,
                                 os.path.join(args.figures, f'task2b_q_over_time_{name}.png'))
                plot_qtable(world, snaps, name, os.path.join(args.figures, f'task2b_qtable_{name}.png'))
        last = {k: np.mean([h[k][-1] for h in results[name]]) for k in ('mean_max_q', 'reach', 'optimal')}
        optimal = np.mean([h['optimal'] for h in results[name]], axis=0)
        below = np.nonzero(optimal < 0.95)[0]
        first = 0 if len(below) == 0 else below[-1] + 1
        print(f'{name:10s} {variant}: final mean max Q {last["mean_max_q"]:.1f}, '
              f'greedy reaches goal {100 * last["reach"]:.0f}%, optimal {100 * last["optimal"]:.0f}%, '
              f'optimal >= 95% from episode '
              f'{first if first < episodes else "-"} (mean over {cfg["seeds"]} seeds)')
    plot_progress(results, os.path.join(args.figures, 'task2b_progress.png'))
    print(f'Q-tables in {args.out}, figures in {args.figures}')


if __name__ == '__main__':
    main()
