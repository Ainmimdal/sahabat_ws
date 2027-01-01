#!/usr/bin/env python3
"""Drive trips through the operator backend and score them by true pose."""

import argparse
from collections import deque
import json
import math
from pathlib import Path
import threading
import time

from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist
from nav_msgs.msg import Path as NavPath
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sahabat_interfaces.msg import OperatorStatus
from sahabat_interfaces.srv import ControlLease, PatrolCommand
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener
import yaml

DOCK = '__map_dock__'


class Runner(Node):
    """Stands in for the tour app."""

    def __init__(self, map_id):
        """Connect to the operator backend and the simulator."""
        super().__init__('trip_runner')
        latched = QoSProfile(
            depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.sim, self.status, self.commands = None, None, []
        self.trace, self.states = [], []
        self.mode = self.create_publisher(
            String, '/operator/mode_state', latched)
        self.control = self.create_publisher(String, '/sim/control', 10)
        self.initial = self.create_publisher(
            PoseWithCovarianceStamped, '/initialpose', 10)
        self.create_subscription(String, '/sim/state', self._sim, 10)
        self.create_subscription(
            OperatorStatus, '/operator/status', self._status, 10)
        self.create_subscription(Twist, '/cmd_vel', self._cmd, 10)
        self.create_subscription(NavPath, '/plan', self._plan, 10)
        self.plans = []
        self.lease_client = self.create_client(
            ControlLease, '/operator/control_lease')
        self.patrol = self.create_client(PatrolCommand, '/operator/patrol')
        self.map_id, self.lease = map_id, ''
        self.truth, self.tf = deque(maxlen=50), Buffer()
        self.listener = TransformListener(self.tf, self)
        self.create_subscription(
            PoseStamped, '/sim/truth', self.truth.append, 50)

    def _sim(self, message):
        self.sim = json.loads(message.data)
        self.trace.append((time.monotonic(), *self.sim['pose']))

    def _status(self, message):
        self.status = message
        if not self.states or self.states[-1][1] != message.navigation_state:
            self.states.append((time.monotonic(), message.navigation_state))

    def _cmd(self, message):
        self.commands.append(
            (time.monotonic(), message.linear.x, message.angular.z))

    def _plan(self, message):
        points = [(round(p.pose.position.x, 2), round(p.pose.position.y, 2))
                  for p in message.poses]
        self.plans.append((time.monotonic(), points[::8]))

    def fix_error(self):
        """Compare the robot's own idea of its pose with the truth."""
        if len(self.truth) < 5:
            return None
        true = self.truth[-3]
        try:
            fix = self.tf.lookup_transform(
                'map', 'base_link', rclpy.time.Time.from_msg(
                    true.header.stamp)).transform
        except Exception:  # noqa: B902 - any TF error means no answer yet
            return None
        position, turn = true.pose.position, true.pose.orientation
        return (
            math.hypot(fix.translation.x - position.x,
                       fix.translation.y - position.y),
            abs(math.remainder(
                2 * math.atan2(fix.rotation.z, fix.rotation.w)
                - 2 * math.atan2(turn.z, turn.w), math.tau)))

    def call(self, client, request, timeout=12.0):
        """Call one service and wait for its answer."""
        if not client.wait_for_service(timeout_sec=timeout):
            raise RuntimeError(f'{client.srv_name} is missing')
        future = client.call_async(request)
        end = time.monotonic() + timeout
        while not future.done() and time.monotonic() < end:
            time.sleep(0.01)
        if not future.done():
            raise RuntimeError(f'{client.srv_name} did not answer')
        return future.result()

    def hold_lease(self):
        """Take or renew control, as the tour app does."""
        request = ControlLease.Request(
            action=ControlLease.Request.RENEW if self.lease
            else ControlLease.Request.ACQUIRE,
            client_id='sahabot', lease_id=self.lease)
        answer = self.call(self.lease_client, request)
        if not answer.success:
            self.lease = ''
            raise RuntimeError(f'lease: {answer.message}')
        self.lease = answer.lease_id or self.lease

    def place(self, pose, visitors=(), **sensors):
        """Put the robot somewhere and tell AMCL where it is."""
        if self.status.navigation_state in ('navigating', 'blocked'):
            self.hold_lease()
            self.call(self.patrol, PatrolCommand.Request(
                command=PatrolCommand.Request.STOP, lease_id=self.lease))
            time.sleep(1.0)
        self.control.publish(String(data=json.dumps(
            {'pose': pose, 'visitors': list(visitors),
             'lidar': True, 'imu': True, **sensors})))
        time.sleep(0.3)
        message = PoseWithCovarianceStamped()
        message.header.frame_id = 'map'
        message.pose.pose.position.x = pose[0]
        message.pose.pose.position.y = pose[1]
        message.pose.pose.orientation.z = math.sin(pose[2] / 2)
        message.pose.pose.orientation.w = math.cos(pose[2] / 2)
        for index, value in ((0, 0.02), (7, 0.02), (35, 0.01)):
            message.pose.covariance[index] = value
        for _ in range(20):
            self.initial.publish(message)
            time.sleep(1.0)
            fix = self.status.pose
            if (math.hypot(fix.x - pose[0], fix.y - pose[1]) < 0.15
                    and abs(math.remainder(fix.theta - pose[2], math.tau))
                    < 0.1):
                return
        raise RuntimeError('AMCL did not accept the start pose')

    def ready(self, timeout=60.0):
        """Wait until the whole stack is up and localized."""
        self.mode.publish(String(data=json.dumps(
            {'mode': 'operations', 'map_id': self.map_id})))
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            status = self.status
            if status and self.sim and all((
                status.map_healthy, status.scan_healthy, status.tf_healthy,
                status.active_map,
            )):
                return
            time.sleep(0.2)
        raise RuntimeError(f'not ready: {self.status}')

    def drive(self, target, goal, limit, on_tick=None):
        """Send one trip and wait for its end; return the measurements."""
        self.states, self.trace, self.commands = [], [], []
        self.plans = []
        self.hold_lease()
        answer = self.call(self.patrol, PatrolCommand.Request(
            command=PatrolCommand.Request.NAVIGATE, waypoint_id=target,
            lease_id=self.lease))
        if not answer.success:
            return {'result': f'refused: {answer.message}'}
        start = renew = time.monotonic()
        result, fixes = 'timeout', []
        while time.monotonic() - start < limit:
            now = time.monotonic()
            if now - renew > 1.0:
                renew = now
                try:
                    self.hold_lease()
                except RuntimeError as error:
                    self.get_logger().warning(str(error))
            if on_tick:
                on_tick(self, now - start)
            fix = self.fix_error()
            if fix:
                fixes.append((now - start, *fix))
            names = [s for _, s in self.states]
            # The old trip's ending is repeated until this one is pending.
            first = names.index('goal_pending') if 'goal_pending' in names \
                else len(names)
            ended = [s for s in names[first:]
                     if s == 'complete' or s.startswith(('failed', 'reject'))]
            if ended and now - start > 1.0:
                result = ended[-1]
                break
            time.sleep(0.1)
        elapsed = time.monotonic() - start
        x, y, yaw = self.sim['pose']
        moved = [math.dist(a[1:3], b[1:3])
                 for a, b in zip(self.trace, self.trace[1:])]
        return {
            'result': result,
            'seconds': round(elapsed, 1),
            'metres': round(sum(moved), 1),
            'stop_error': round(math.hypot(x - goal[0], y - goal[1]), 3),
            'yaw_error': round(abs(math.remainder(yaw - goal[2], math.tau)), 3),
            'wall': round(self.sim['clearance'], 3),
            'person': round(self.sim['person_gap'], 3),
            'fix_error': round(max((f[1] for f in fixes), default=9), 3),
            'fix_typical': round(sorted(
                f[1] for f in fixes)[len(fixes) // 2], 3) if fixes else 9,
            'fix_yaw': round(max((f[2] for f in fixes), default=9), 3),
            'settle': self.settle(elapsed, goal),
            'reverse': sum(1 for c in self.commands if c[1] < -0.01),
            'states': [(round(t - start, 1), s) for t, s in self.states],
            'route': answer.message,
        }

    def trace_rows(self):
        """Return [time, x, y, yaw, speed, turn rate] twice a second."""
        rows, command = [], 0
        for stamp, x, y, yaw in self.trace[::5]:
            while (command + 1 < len(self.commands)
                   and self.commands[command + 1][0] <= stamp):
                command += 1
            speed = self.commands[command][1:] if self.commands else (0, 0)
            rows.append([round(v, 3) for v in (
                stamp - self.trace[0][0], x, y, yaw, *speed)])
        return rows

    def plan_rows(self):
        """Return [time, path] for every plan."""
        return [[round(t - self.trace[0][0], 1), path]
                for t, path in self.plans]

    def settle(self, elapsed, goal):
        """Return seconds spent within 0.3 m of the goal before the end."""
        end = self.trace[-1][0]
        far = [t for t, x, y, _ in self.trace
               if math.hypot(x - goal[0], y - goal[1]) > 0.3]
        return round(end - far[-1], 1) if far else round(elapsed, 1)


def load_stops(maps, map_id):
    """Return {name: (waypoint id, pose)} for the enabled stops and dock."""
    folder = Path(maps) / 'waypoint_sets' / map_id
    active = yaml.safe_load((folder / 'index.yaml').read_text())
    tour = yaml.safe_load(
        (folder / f"{active['active_set_id']}.yaml").read_text())
    stops = {
        w['name'].split('_')[-1]: (w['id'], (w['x'], w['y'], w['yaw']))
        for w in tour['waypoints'] if w['enabled']
    }
    dock = yaml.safe_load((folder / 'dock.yaml').read_text())['dock']
    stops['D'] = (DOCK, (dock['x'], dock['y'], dock['yaw']))
    return stops


def main():
    """Run the requested trips and write one JSON line each."""
    parser = argparse.ArgumentParser()
    parser.add_argument('trips', help='for example 1-2,5-2 or all')
    parser.add_argument('--maps', required=True)
    parser.add_argument('--map-id', default='gallerysq4')
    parser.add_argument('--out', required=True)
    parser.add_argument('--shard', default='0/1')
    parser.add_argument('--limit', type=float, default=300.0)
    parser.add_argument('--trace', action='store_true')
    parser.add_argument('--keep-going', action='store_true',
                        help='start each trip where the last one ended')
    args = parser.parse_args()
    stops = load_stops(args.maps, args.map_id)
    trips = (
        [(a, b) for a in stops for b in stops if a != b]
        if args.trips == 'all'
        else [tuple(t.split('-')) for t in args.trips.split(',')]
    )
    index, count = map(int, args.shard.split('/'))
    rclpy.init()
    runner = Runner(args.map_id)
    executor = SingleThreadedExecutor()
    executor.add_node(runner)
    threading.Thread(target=executor.spin, daemon=True).start()
    runner.ready()
    with open(args.out, 'a') as out:
        for number, (a, b) in enumerate(trips[index::count]):
            if number == 0 or not args.keep_going:
                runner.place(stops[a][1])
            row = runner.drive(stops[b][0], stops[b][1], args.limit)
            row = {'trip': f'{a}-{b}', **row}
            if args.trace:
                row['trace'] = runner.trace_rows()
                row['plans'] = runner.plan_rows()
            out.write(json.dumps(row) + '\n')
            out.flush()
            row.pop('trace', None)
            row.pop('plans', None)
            print(json.dumps(row), flush=True)
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
