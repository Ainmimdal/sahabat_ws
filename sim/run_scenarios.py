#!/usr/bin/env python3
"""
Put people and sensor failures in the way of one trip and score it.

Every scenario drives stop 1 to stop 2 of gallerysq4. That trip passes a
1.25 m doorway at (-0.47, 2.93) after about 8 s and turns at (0.1, 5.4).
Times count from the moment the trip is sent.
"""

import argparse
import json
import math
import random
import threading
import time

import rclpy
from rclpy.executors import SingleThreadedExecutor
from run_trips import load_stops, Runner
from std_msgs.msg import String


def still(x, y, **times):
    """One person standing."""
    return {'path': [[x, y]], **times}


def crowd(count=10, seed=3):
    """People strolling about in the hall; they step aside for the robot."""
    rng = random.Random(seed)
    people = []
    while len(people) < count:
        a = [rng.uniform(-1.2, 2.2), rng.uniform(3.6, 7.0)]
        b = [rng.uniform(-1.2, 2.2), rng.uniform(3.6, 7.0)]
        people.append({'path': [a, b], 'speed': rng.uniform(0.3, 0.8)})
    return people


DOORWAY = ((-0.75, 2.95), (-0.15, 2.95))
# name: (what should happen, visitors, {seconds: control message})
SCENARIOS = {
    'empty': ('complete', [], {}),
    'beside_path': ('complete', [still(-0.75, 4.0)], {}),
    'on_path': ('complete', [still(-0.03, 4.4)], {}),
    'steps_in': ('complete', [
        still(-0.02, 4.45, **{'from': 11.0, 'until': 20.0})], {}),
    'doorway_20s': ('complete', [
        still(x, y, until=25.0) for x, y in DOORWAY], {}),
    'doorway_shut': ('failed', [still(x, y) for x, y in DOORWAY], {}),
    'crossing': ('complete', [
        {'path': [[-0.9, 4.6], [1.4, 4.6]], 'speed': 0.8},
        {'path': [[1.3, 6.9], [1.3, 4.6]], 'speed': 0.6}], {}),
    'rude_crossing': ('complete', [
        {'path': [[-1.0, 4.6], [2.0, 4.6]], 'speed': 0.8,
         'gives_way': False}], {}),
    'crowd': ('complete', crowd(), {}),
    'lidar_lost': ('stop', [], {10.0: {'lidar': False}}),
    'lidar_gap': ('complete', [], {
        10.0: {'lidar': False}, 15.0: {'lidar': True}}),
}


class Watch:
    """Follow the robot and the people during one trip."""

    def __init__(self, runner, visitors, events):
        """Remember what to change and when."""
        self.runner, self.events = runner, dict(events)
        self.visitors, self.sent = visitors, False
        self.gap = self.hit_speed = self.coast = 0.0
        self.gap, self.bumps, self.touching = math.inf, 0, False
        self.lost_at, self.stopped_after, self.longest_still = None, None, 0.0
        self.still_since, self.diagnostics = None, []

    def __call__(self, runner, seconds):
        """Run once per tick of Runner.drive."""
        if not self.sent:
            self.sent = True
            runner.control.publish(String(data=json.dumps(
                {'visitors': self.visitors})))
        for due in [t for t in self.events if t <= seconds]:
            event = self.events.pop(due)
            runner.control.publish(String(data=json.dumps(event)))
            if event.get('lidar') is False:
                self.lost_at = (seconds, runner.sim['pose'][:2])
        state = runner.sim
        speed = abs(state['v'])
        gap = state['gap'] if state['visitors'] else math.inf
        self.gap = min(self.gap, gap)
        if gap < 0.0:
            self.bumps += not self.touching
            self.hit_speed = max(self.hit_speed, speed)
        self.touching = gap < 0.0
        if speed > 0.02 or abs(state['w']) > 0.05:
            self.still_since = None
        else:
            self.still_since = self.still_since or seconds
            self.longest_still = max(
                self.longest_still, seconds - self.still_since)
        if self.lost_at and self.stopped_after is None and speed < 0.02:
            self.stopped_after = round(seconds - self.lost_at[0], 1)
            self.coast = math.dist(self.lost_at[1], state['pose'][:2])
        text = runner.status.diagnostic_message
        if text not in self.diagnostics:
            self.diagnostics.append(text)

    def row(self):
        """Return the measurements."""
        row = {
            'gap': round(min(self.gap, 99.0), 2), 'bumps': self.bumps,
            'hit_speed': round(self.hit_speed, 2),
            'longest_still': round(self.longest_still, 1),
            'diagnostics': self.diagnostics,
        }
        if self.lost_at:
            row.update(stopped_after=self.stopped_after,
                       coast=round(self.coast, 2))
        return row


def main():
    """Run the chosen scenarios and write one JSON line each."""
    parser = argparse.ArgumentParser()
    parser.add_argument('names', help=f'all or some of {",".join(SCENARIOS)}')
    parser.add_argument('--maps', required=True)
    parser.add_argument('--out', required=True)
    parser.add_argument('--shard', default='0/1')
    parser.add_argument('--limit', type=float, default=120.0)
    parser.add_argument('--trace', action='store_true')
    args = parser.parse_args()
    names = list(SCENARIOS) if args.names == 'all' else args.names.split(',')
    index, count = map(int, args.shard.split('/'))
    stops = load_stops(args.maps, 'gallerysq4')
    rclpy.init()
    runner = Runner('gallerysq4')
    executor = SingleThreadedExecutor()
    executor.add_node(runner)
    threading.Thread(target=executor.spin, daemon=True).start()
    runner.ready()
    with open(args.out, 'a') as out:
        for name in names[index::count]:
            expected, visitors, events = SCENARIOS[name]
            runner.place(stops['1'][1])
            time.sleep(1.0)
            watch = Watch(runner, visitors, events)
            row = runner.drive(
                stops['2'][0], stops['2'][1], args.limit, watch)
            row = {'trip': name, 'expected': expected, **row, **watch.row()}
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
