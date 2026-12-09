#!/usr/bin/env python3
"""Task 2b: execute the learned Q-learning policy on the real TurtleBot3 (no global planner).

The Q-table comes from qlearning_grid.py (data/task2b/q_<variant>.npz), the grid from
config/qlearning.yaml. In every step the program determines the state (grid cell and heading) from
the robot pose, chooses the greedy action argmax_a Q(s, a) and executes it with /cmd_vel:
    forward     drive straight to the centre of the next cell
    left/right  rotate on the spot to the next compass heading (90 deg)
    stay        wait 1 s
Motions are "move, stop, measure": the error is measured while the robot stands, the robot then
rotates (0.3 rad/s) or drives (0.12 m/s) for the time this error needs, stops, waits 2 s until the
pose has settled, and measures again (until within 0.06 rad / 0.25 m, at most 4 corrections;
with 0.10 m the robot turned on the spot for corrections of a few cm).
Reason: in the lab (robot 15, Wi-Fi) the robot reacted to /cmd_vel only 1-1.5 s after it was
sent; a continuous P-controller then overshot by up to 1 rad and swung back and forth (first
version, 2026-12-09). A forward first turns towards the target centre, then drives.
until the robot is in the goal cell (waypoint 4) or after --max-steps actions.
Pose: TF map -> base_footprint (AMCL map -> odom plus odometry, updated continuously; the
/amcl_pose topic alone is only updated every 0.1 m / 0.1 rad). The heading of the state is the yaw
rounded to the nearest compass direction; before the first action the robot turns to it (not
counted as an action).
Safety: forward stops and the run ends if the laser sees something closer than 0.35 m in front
(+-25 deg, at least 3 beams); the policy only knows the map. With 1-1.5 s delay the robot still drives ~0.15 m
after the stop.

RViz (config/mp2.rviz): topic /waypoints shows the grid, blocked/unreachable cells (grey), the
goal cell (green), the cell of waypoint 3 (orange) and the route the greedy policy predicts from the
current state (red); mp2/driven_estimated the driven path (green).

Log (JSON in --out): per action time, state, Q-values, action, reward, cell measured after the
action, and the pose before/after.

Start: robot drivers and lab.launch.py nav2:=false (map_server, AMCL, RViz) running; start this
program (the grid appears in RViz), place the robot anywhere in the start cell (figures/
task2b_grid.png), set "2D Pose Estimate" in RViz, check that the robot is in the start cell, then
press Enter. The exact position in the cell does not matter: the first forward drives to a cell
centre.
--fake: no robot; the pose is integrated from the commanded velocities (test of the program),
--fake-delay s applies them s seconds late (as the Wi-Fi delay in the lab).

Example:
    python3 q_policy_robot.py --tag start1
    python3 q_policy_robot.py --tag test --fake --fake-start 5.2 3.0 1.57
"""
import argparse
import json
import math
import os
import sys
import time

import numpy as np
import rclpy
import yaml
from geometry_msgs.msg import Point, PoseStamped, Twist
from nav_msgs.msg import Path
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from qlearning_grid import ACTIONS, GridWorld, HEADINGS, MP2  # noqa: E402

V, W = 0.12, 0.3                # driving / rotating speed [m/s], [rad/s] (Waffle Pi max: 0.26, 1.82)
POS_TOL, YAW_TOL = 0.25, 0.06   # [m], [rad]; the state only needs the cell (1.58 m)
SETTLE = 2.0                    # wait after every motion until the pose is current [s]
CORRECTIONS = 4                 # motions per rotation / drive at most
STOP_DIST = 0.35                # laser stop [m]


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


class PolicyRunner(Node):
    def __init__(self, args):
        super().__init__('q_policy_robot')
        with open(args.config) as f:
            self.world = GridWorld(yaml.safe_load(f))
        self.q = np.load(os.path.join(args.out, f'q_{args.variant}.npz'))['q']
        self.fake = args.fake
        self.fake_pose = list(args.fake_start)
        self.fake_delay = args.fake_delay
        self.fake_cmds = []             # (time, v, w) commanded, applied after fake_delay
        self.cmd = (0.0, 0.0)
        self.front = math.inf
        self.cmd_pub = self.create_publisher(Twist, 'cmd_vel', 10)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.marker_pub = self.create_publisher(MarkerArray, 'waypoints', latched)
        self.path_pub = self.create_publisher(Path, 'mp2/driven_estimated', latched)
        self.path = Path()
        self.path.header.frame_id = 'map'
        self.create_subscription(LaserScan, 'scan', self.on_scan, qos_profile_sensor_data)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.last = time.monotonic()
        self.create_timer(0.05, self.on_timer)
        self.create_timer(1.0, self.publish_markers)
        self.route = []

    # ---------- sensing ----------
    def on_scan(self, msg):
        # third smallest range: the LDS-01 gives single spurious readings near range_min (0.13 m in
        # the lab, 2026-12-09), which stopped a run
        front = sorted(r for k, r in enumerate(msg.ranges)
                       if abs(wrap(msg.angle_min + k * msg.angle_increment)) < math.radians(25)
                       and msg.range_min < r < msg.range_max)
        self.front = front[2] if len(front) > 2 else math.inf

    def pose(self):
        if self.fake:
            return tuple(self.fake_pose)
        try:
            t = self.tf_buffer.lookup_transform('map', 'base_footprint', Time())
        except TransformException:
            return None
        q = t.transform.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        return t.transform.translation.x, t.transform.translation.y, yaw

    def on_timer(self):
        now = time.monotonic()
        dt, self.last = now - self.last, now
        if self.fake:
            x, y, yaw = self.fake_pose
            while self.fake_cmds and self.fake_cmds[0][0] <= now - self.fake_delay:
                self.cmd = self.fake_cmds.pop(0)[1:]
            v, w = self.cmd
            self.fake_pose = [x + v * math.cos(yaw) * dt, y + v * math.sin(yaw) * dt, wrap(yaw + w * dt)]
        p = self.pose()
        if p is not None:
            ps = PoseStamped()
            ps.header.frame_id = 'map'
            ps.header.stamp = self.get_clock().now().to_msg()
            ps.pose.position.x, ps.pose.position.y = p[0], p[1]
            ps.pose.orientation.z, ps.pose.orientation.w = math.sin(p[2] / 2), math.cos(p[2] / 2)
            self.path.poses.append(ps)
            self.path.header.stamp = ps.header.stamp
            if len(self.path.poses) % 10 == 0:
                self.path_pub.publish(self.path)

    # ---------- acting ----------
    def send(self, v, w):
        if self.fake:
            self.fake_cmds.append((time.monotonic(), v, w))
        t = Twist()
        t.linear.x, t.angular.z = float(v), float(w)
        self.cmd_pub.publish(t)

    def wait(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)

    def move(self, v, w, duration):
        """Constant velocity for duration, then stop and wait until the pose has settled.
        Returns 'laser stop' if an obstacle appears in front while driving, else 'ok'."""
        end = time.monotonic() + duration
        result = 'ok'
        while time.monotonic() < end:
            if v > 0 and not self.fake and self.front < STOP_DIST:
                result = 'laser stop'
                break
            self.send(v, w)
            rclpy.spin_once(self, timeout_sec=0.05)
        self.send(0, 0)
        self.wait(SETTLE)
        return result

    def rotate_to(self, yaw_goal, tol=YAW_TOL):
        for _ in range(CORRECTIONS):
            err = wrap(yaw_goal - self.pose()[2])
            if abs(err) < tol:
                return 'ok'
            self.move(0.0, math.copysign(W, err), abs(err) / W)
        return 'ok' if abs(wrap(yaw_goal - self.pose()[2])) < 2 * tol else 'not reached'

    def drive_to(self, goal):
        for _ in range(CORRECTIONS):
            x, y, _ = self.pose()
            dist = math.hypot(goal[0] - x, goal[1] - y)
            if dist < POS_TOL:
                return 'ok'
            self.rotate_to(math.atan2(goal[1] - y, goal[0] - x), tol=0.1)
            if self.move(V, 0.0, dist / V) == 'laser stop':
                return 'laser stop'
        x, y, _ = self.pose()
        return 'ok' if math.hypot(goal[0] - x, goal[1] - y) < 2 * POS_TOL else 'not reached'

    # ---------- state ----------
    def state(self):
        x, y, yaw = self.pose()
        i, j = self.world.cell_of(x, y)
        h = int(round(yaw / (math.pi / 2))) % 4
        return i, j, h

    def predicted_route(self, s, max_steps):
        cells = [s[:2]]
        for _ in range(max_steps):
            s, _, done = self.world.step(s, int(np.argmax(self.q[s])))
            if s[:2] != cells[-1]:
                cells.append(s[:2])
            if done:
                break
        return cells

    def publish_markers(self):
        w, ma = self.world, MarkerArray()
        stamp = self.get_clock().now().to_msg()

        def marker(ns, mid, mtype, color, scale):
            m = Marker()
            m.header.frame_id, m.header.stamp = 'map', stamp
            m.ns, m.id, m.type, m.action = ns, mid, mtype, Marker.ADD
            m.pose.orientation.w = 1.0
            m.scale.x, m.scale.y, m.scale.z = (float(v) for v in scale)
            m.color.r, m.color.g, m.color.b, m.color.a = (float(v) for v in color)
            return m

        lines = marker('grid', 0, Marker.LINE_LIST, (0.2, 0.4, 1.0, 0.8), (0.02, 0, 0))
        ox, oy, c, n = w.origin[0], w.origin[1], w.cell, w.n
        for k in range(n + 1):
            for x0, y0, x1, y1 in ((ox + k * c, oy, ox + k * c, oy + n * c),
                                   (ox, oy + k * c, ox + n * c, oy + k * c)):
                lines.points += [Point(x=float(x0), y=float(y0)), Point(x=float(x1), y=float(y1))]
        ma.markers.append(lines)
        for i in range(n):
            for j in range(n):
                if (i, j) in (w.goal, w.marker) or (i, j) not in w.reachable:
                    color = ((0.1, 0.8, 0.1, 0.35) if (i, j) == w.goal else
                             (1.0, 0.6, 0.0, 0.35) if (i, j) == w.marker else (0.3, 0.3, 0.3, 0.45))
                    cx, cy = w.centre(i, j)
                    m = marker('cells', i * n + j, Marker.CUBE, color, (c, c, 0.01))
                    m.pose.position.x, m.pose.position.y = float(cx), float(cy)
                    ma.markers.append(m)
        route = marker('policy route', 0, Marker.LINE_STRIP, (1.0, 0.1, 0.1, 0.9), (0.05, 0, 0))
        for i, j in self.route:
            cx, cy = w.centre(i, j)
            route.points.append(Point(x=float(cx), y=float(cy), z=0.02))
        if len(route.points) < 2:
            route.action = Marker.DELETE
        ma.markers.append(route)
        self.marker_pub.publish(ma)

    # ---------- run ----------
    def run(self, max_steps):
        while self.pose() is None:
            self.get_logger().info('waiting for TF map -> base_footprint (AMCL pose set in RViz?)',
                                   throttle_duration_sec=5)
            rclpy.spin_once(self, timeout_sec=0.1)
        log = []
        s = self.state()
        if s[:2] not in self.world.reachable:
            self.get_logger().error(f'start cell {s[:2]} is blocked or not reachable')
            return log, 'invalid start'
        self.get_logger().info(f'start: cell {s[:2]}, heading {HEADINGS[s[2]]}; '
                               f'turning to {s[2] * 90} deg')
        self.rotate_to(s[2] * math.pi / 2)
        result = 'max steps'
        for k in range(1, max_steps + 1):
            if s[:2] == self.world.goal:
                result = 'goal'
                break
            self.route = self.predicted_route(s, max_steps)
            self.publish_markers()
            a = int(np.argmax(self.q[s]))
            s_model, r, _ = self.world.step(s, a)
            pose0, t0 = self.pose(), time.time()
            if ACTIONS[a] == 'forward':
                outcome = 'blocked (no move)' if s_model == s else self.drive_to(self.world.centre(*s_model[:2]))
            elif ACTIONS[a] in ('left', 'right'):
                outcome = self.rotate_to(s_model[2] * math.pi / 2)
            else:
                self.wait(1.0)
                outcome = 'ok'
            measured = self.state()
            # the cell is measured (AMCL); the heading is the commanded one (the yaw is controlled to it)
            s_next = (measured[0], measured[1], s_model[2])
            entry = {'step': k, 't_start': t0, 't_end': time.time(), 'state': list(s),
                     'q': [round(float(v), 2) for v in self.q[s]], 'action': ACTIONS[a],
                     'reward': r, 'model_next': list(s_model), 'measured_next': list(measured),
                     'outcome': outcome, 'pose_before': [round(v, 3) for v in pose0],
                     'pose_after': [round(v, 3) for v in self.pose()]}
            log.append(entry)
            self.get_logger().info(f'{k:2d} state {s} {ACTIONS[a]:7s} -> measured {measured}'
                                   f' (model {s_model}) {outcome}')
            if outcome == 'laser stop':
                result = outcome
                break
            if s_next[:2] != s_model[:2]:
                self.get_logger().warn(f'measured cell {s_next[:2]} differs from model {s_model[:2]}')
            if s_next[:2] not in self.world.reachable:
                result = 'left reachable cells'
                break
            s = s_next
        else:
            if s[:2] == self.world.goal:
                result = 'goal'
        self.route = []
        self.publish_markers()
        return log, result


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--tag', required=True, help='name of the run in the log file')
    p.add_argument('--variant', default='base', help='Q-table q_<variant>.npz')
    p.add_argument('--config', default=os.path.join(MP2, 'config', 'qlearning.yaml'))
    p.add_argument('--out', default=os.path.join(MP2, 'data', 'task2b'))
    p.add_argument('--max-steps', type=int, default=50)
    p.add_argument('--no-prompt', action='store_true')
    p.add_argument('--fake', action='store_true', help='no robot: integrate the commanded velocities')
    p.add_argument('--fake-delay', type=float, default=0.0, help='[s] fake: delay of the commands')
    p.add_argument('--fake-start', type=float, nargs=3, default=[5.2, 3.0, 1.57], metavar=('X', 'Y', 'YAW'))
    args = p.parse_args()
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = PolicyRunner(args)
    log, result = [], 'interrupted'
    try:
        node.wait(1.0)
        node.publish_markers()   # grid in RViz while the robot is placed
        if not args.no_prompt:
            input('Robot placed and pose set in RViz? Enter to start ')
        t0 = time.time()
        log, result = node.run(args.max_steps)
    except KeyboardInterrupt:
        pass
    finally:
        node.send(0, 0)
        node.path_pub.publish(node.path)
    actions = len(log)
    node.get_logger().info(f'result: {result} after {actions} actions')
    name = os.path.join(args.out, f'policy_{args.tag}_{time.strftime("%Y%m%d_%H%M%S")}.json')
    with open(name, 'w') as f:
        json.dump({'tag': args.tag, 'variant': args.variant, 'fake': args.fake, 'result': result,
                   'actions': actions, 'duration_s': round(time.time() - t0, 1) if log else 0,
                   'steps': log}, f, indent=1)
    print(f'log: {name}')
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
