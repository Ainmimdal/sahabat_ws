#!/usr/bin/env python3
"""
Simulated Sahabat: wheels, gyro, lidar, walls and visitors.

Replaces only the hardware. It reads /cmd_vel and publishes /wheel_odom, /imu
and /scan_raw, so the real scan filter, EKF, AMCL, Nav2, arbiter and operator
backend all run unchanged. The true pose goes out on /sim/truth, where nothing
but the test runner listens.
"""

import json
import math
from pathlib import Path

from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry
from numba import njit
import numpy as np
from PIL import Image
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from scipy.ndimage import distance_transform_edt
from sensor_msgs.msg import Imu, LaserScan
from std_msgs.msg import String
import yaml

LIDAR_FORWARD = 0.07
BEAMS = 1600
LIDAR_RANGE = 12.0


def load_walls(map_yaml):
    """Return (distance to nearest wall in metres, resolution, origin)."""
    map_yaml = Path(map_yaml)
    data = yaml.safe_load(map_yaml.read_text())
    image = np.array(
        Image.open(map_yaml.parent / data['image']).convert('L')
    )[::-1]
    occupied = (255 - image) / 255.0 > data['occupied_thresh']
    distance = distance_transform_edt(~occupied) * data['resolution']
    return distance.astype(np.float64), data['resolution'], data['origin'][:2]


@njit(cache=True)
def _distance(grid, res, ox, oy, x, y):
    col, row = int((x - ox) / res), int((y - oy) / res)
    if row < 0 or col < 0 or row >= grid.shape[0] or col >= grid.shape[1]:
        return -1.0
    return grid[row, col]


@njit(cache=True)
def cast(grid, res, ox, oy, x, y, angles, circles, limit):
    """Measure the range along each world angle; circles are (x, y, r)."""
    ranges = np.empty(len(angles))
    for i in range(len(angles)):
        dx, dy = math.cos(angles[i]), math.sin(angles[i])
        best = limit
        for k in range(len(circles)):
            cx, cy = circles[k, 0] - x, circles[k, 1] - y
            along = cx * dx + cy * dy
            gap = circles[k, 2] ** 2 - (cx * cx + cy * cy - along * along)
            if along > 0.0 and gap > 0.0:
                best = min(best, max(0.0, along - math.sqrt(gap)))
        t = 0.0
        while t < best:
            free = _distance(grid, res, ox, oy, x + t * dx, y + t * dy)
            if free < 0.0:
                t = best
                break
            if free < res * 0.5:
                break
            t += max(free - res, res * 0.5)
        ranges[i] = min(t, best)
    return ranges


def whole_rpm(v, w):
    """Round wheel speeds towards zero, as the motor interface does."""
    metres_per_rpm = math.tau * 0.0875 / 60.0
    left, right = (
        int((v + side * w * 0.33 / 2) / metres_per_rpm) * metres_per_rpm
        for side in (-1, 1))
    return (left + right) / 2, (right - left) / 0.33


class Visitor:
    """
    One person: two legs for the lidar, one body for contact.

    path: points walked in a loop at speed; a single point stands still.
    from/until: seconds (simulation time) during which the person is there.
    gives_way: stop walking rather than walk into the robot.
    """

    DEPTH, SHOULDER = 0.14, 0.09

    def __init__(self, spec):
        """Read one visitor from the scenario."""
        self.path = [tuple(map(float, p)) for p in spec['path']]
        self.speed = float(spec.get('speed', 0.0))
        self.start = float(spec.get('from', 0.0))
        self.end = float(spec.get('until', math.inf))
        self.gives_way = bool(spec.get('gives_way', True))
        self.x, self.y = self.path[0]
        self.heading, self.leg = 0.0, 1

    def present(self, now):
        """Return whether the person is in the gallery at this time."""
        return self.start <= now < self.end

    def step(self, dt, robot):
        """Walk towards the next point."""
        if self.speed <= 0.0 or len(self.path) < 2:
            return
        tx, ty = self.path[self.leg % len(self.path)]
        gap = math.hypot(tx - self.x, ty - self.y)
        if gap < self.speed * dt:
            self.leg += 1
            return
        self.heading = math.atan2(ty - self.y, tx - self.x)
        nx = self.x + self.speed * dt * math.cos(self.heading)
        ny = self.y + self.speed * dt * math.sin(self.heading)
        now_gap = math.hypot(self.x - robot[0], self.y - robot[1])
        next_gap = math.hypot(nx - robot[0], ny - robot[1])
        if self.gives_way and next_gap < 0.75 and next_gap < now_gap:
            return
        self.x, self.y = nx, ny

    def gap(self, x, y):
        """Return the distance from a point to the body, seen from above."""
        dx, dy = x - self.x, y - self.y
        sx, sy = -math.sin(self.heading), math.cos(self.heading)
        along = max(-self.SHOULDER, min(self.SHOULDER, dx * sx + dy * sy))
        return math.hypot(dx - along * sx, dy - along * sy) - self.DEPTH

    def legs(self):
        """Return the two shins that cross the lidar plane."""
        sx, sy = -math.sin(self.heading), math.cos(self.heading)
        return [
            (self.x + side * 0.12 * sx, self.y + side * 0.12 * sy, 0.06)
            for side in (-1, 1)
        ]


class GallerySim(Node):
    """Physics and sensors at 50 Hz, lidar at 10 Hz."""

    def __init__(self):
        """Load the walls and start the timers."""
        super().__init__('gallery_sim')
        self.declare_parameter('map_yaml', '')
        self.declare_parameter('x', 0.0)
        self.declare_parameter('y', 0.0)
        self.declare_parameter('yaw', 0.0)
        self.declare_parameter('seed', 1)
        self.declare_parameter('robot_radius', 0.25)
        # Measured on the robot in October: in-place turns over-count ~7.5%.
        self.declare_parameter('wheel_turn_error', 1.075)
        self.declare_parameter('motor_lag', 0.12)
        self.grid, self.res, (self.ox, self.oy) = load_walls(
            self.get_parameter('map_yaml').value)
        self.rng = np.random.default_rng(self.get_parameter('seed').value)
        self.radius = self.get_parameter('robot_radius').value
        self.turn_error = self.get_parameter('wheel_turn_error').value
        self.lag = self.get_parameter('motor_lag').value
        self.pose = [self.get_parameter(k).value for k in ('x', 'y', 'yaw')]
        self.odom = [0.0, 0.0, 0.0]
        self.v = self.w = 0.0
        self.command, self.command_at = (0.0, 0.0), -1.0
        self.visitors, self.lidar_on, self.imu_on = [], True, True
        self.time = self.odom_due = 0.0
        self.touching, self.gap_now = False, math.inf
        self.clearance = self.person_gap = math.inf
        self.scan_angles = np.linspace(-math.pi, math.pi, BEAMS, False)
        cast(self.grid, self.res, self.ox, self.oy, 0.0, 0.0,
             self.scan_angles[:2], np.zeros((1, 3)), 1.0)

        self.odom_pub = self.create_publisher(Odometry, '/wheel_odom', 10)
        self.imu_pub = self.create_publisher(Imu, '/imu', 10)
        self.scan_pub = self.create_publisher(LaserScan, '/scan_raw', 10)
        self.truth_pub = self.create_publisher(PoseStamped, '/sim/truth', 10)
        self.event_pub = self.create_publisher(String, '/sim/state', 10)
        self.create_subscription(Twist, '/cmd_vel', self._command, 10)
        self.create_subscription(String, '/sim/control', self._control, 10)
        self.last = self.get_clock().now()
        self.create_timer(0.02, self._step)
        self.create_timer(0.1, self._scan)
        self.create_timer(0.1, self._state)

    def _command(self, message):
        self.command = (message.linear.x, message.angular.z)
        self.command_at = self.time

    def _control(self, message):
        """Apply {"pose": [x,y,yaw], "visitors": [...], "lidar": bool}."""
        data = json.loads(message.data)
        if 'pose' in data:
            self.pose = list(map(float, data['pose']))
            self.v = self.w = 0.0
        if 'visitors' in data:
            self.time = self.odom_due = 0.0
            self.command_at = -1.0
            self.visitors = [Visitor(item) for item in data['visitors']]
        self.lidar_on = bool(data.get('lidar', self.lidar_on))
        self.imu_on = bool(data.get('imu', self.imu_on))
        self.clearance = self.person_gap = math.inf
        self.touching = False

    def _step(self):
        now = self.get_clock().now()
        dt = min(0.1, (now - self.last).nanoseconds * 1e-9)
        self.last = now
        if dt <= 0.0:
            return
        self.time += dt
        fresh = 0.0 <= self.time - self.command_at < 0.5
        want_v, want_w = self.command if fresh else (0.0, 0.0)
        want_v, want_w = whole_rpm(want_v, want_w)
        blend = 1.0 - math.exp(-dt / self.lag)
        self.v += (want_v - self.v) * blend
        self.w += (want_w - self.w) * blend
        v, w = self.v, self.w
        x, y, yaw = self.pose
        nx = x + v * math.cos(yaw + w * dt / 2) * dt
        ny = y + v * math.sin(yaw + w * dt / 2) * dt
        people = [p for p in self.visitors if p.present(self.time)]
        for person in people:
            person.step(dt, self.pose)
        wall = _distance(self.grid, self.res, self.ox, self.oy, nx, ny)
        gap = min((p.gap(nx, ny) for p in people), default=math.inf)
        self.clearance = min(self.clearance, wall)
        self.gap_now = gap - self.radius
        self.person_gap = min(self.person_gap, self.gap_now)
        self.touching = min(wall, gap) < self.radius
        old_wall = _distance(self.grid, self.res, self.ox, self.oy, x, y)
        if wall >= self.radius or wall >= old_wall:
            self.pose = [nx, ny, math.remainder(yaw + w * dt, math.tau)]
        else:
            self.pose[2] = math.remainder(yaw + w * dt, math.tau)
            v = 0.0

        wheel_w = w * self.turn_error
        ox, oy, oyaw = self.odom
        self.odom = [ox + v * math.cos(oyaw) * dt, oy + v * math.sin(oyaw) * dt,
                     oyaw + wheel_w * dt]
        stamp = now.to_msg()
        odom = Odometry()
        odom.header.stamp, odom.header.frame_id = stamp, 'odom'
        odom.child_frame_id = 'base_link'
        odom.pose.pose.position.x, odom.pose.pose.position.y = self.odom[:2]
        odom.pose.pose.orientation.z = math.sin(self.odom[2] / 2)
        odom.pose.pose.orientation.w = math.cos(self.odom[2] / 2)
        odom.twist.twist.linear.x = v + self.rng.normal(0, 0.004)
        odom.twist.twist.angular.z = wheel_w + self.rng.normal(0, 0.01)
        odom.twist.covariance[0] = odom.twist.covariance[35] = 0.01
        odom.pose.covariance[0] = odom.pose.covariance[7] = 0.01
        odom.pose.covariance[35] = 0.01
        # The motor interface on the robot reports at 20 Hz.
        if self.time >= self.odom_due:
            self.odom_due = self.time + 0.049
            self.odom_pub.publish(odom)
        if self.imu_on:
            imu = Imu()
            imu.header.stamp, imu.header.frame_id = stamp, 'imu_link'
            imu.orientation.w = 1.0
            imu.angular_velocity.z = w + self.rng.normal(0, 0.005)
            imu.angular_velocity_covariance[0] = 1e-4
            imu.angular_velocity_covariance[4] = 1e-4
            imu.angular_velocity_covariance[8] = 1e-4
            imu.linear_acceleration.z = 9.81
            self.imu_pub.publish(imu)

    def _scan(self):
        if not self.lidar_on:
            return
        x, y, yaw = self.pose
        x += LIDAR_FORWARD * math.cos(yaw)
        y += LIDAR_FORWARD * math.sin(yaw)
        legs = [leg for p in self.visitors if p.present(self.time)
                for leg in p.legs()]
        # Mounted upside down and backwards: lidar angle 0 looks to the rear.
        world = yaw + math.pi - self.scan_angles
        ranges = cast(self.grid, self.res, self.ox, self.oy, x, y, world,
                      np.array(legs or [(1e6, 1e6, 0.0)]), LIDAR_RANGE)
        ranges = ranges + self.rng.normal(0, 0.01, BEAMS)
        ranges[ranges >= LIDAR_RANGE - 0.05] = math.inf
        scan = LaserScan()
        scan.header.stamp = self.get_clock().now().to_msg()
        scan.header.frame_id = 'lidar_link'
        scan.angle_min = -math.pi
        scan.angle_max = math.pi - math.tau / BEAMS
        scan.angle_increment = math.tau / BEAMS
        scan.scan_time, scan.range_min, scan.range_max = 0.1, 0.05, 30.0
        scan.ranges = ranges.astype(np.float32).tolist()
        self.scan_pub.publish(scan)

    def _state(self):
        # Close enough to the last physics step: at most 20 ms apart.
        now = self.last
        truth = PoseStamped()
        truth.header.stamp, truth.header.frame_id = now.to_msg(), 'map'
        truth.pose.position.x, truth.pose.position.y = self.pose[:2]
        truth.pose.orientation.z = math.sin(self.pose[2] / 2)
        truth.pose.orientation.w = math.cos(self.pose[2] / 2)
        self.truth_pub.publish(truth)
        self.event_pub.publish(String(data=json.dumps({
            'time': round(self.time, 2), 'pose': self.pose,
            'v': round(self.v, 3), 'w': round(self.w, 3),
            'gap': float(min(self.gap_now, 99.0)),
            'touching': bool(self.touching),
            'clearance': float(min(self.clearance, 99.0)),
            'person_gap': float(min(self.person_gap, 99.0)),
            'visitors': [[p.x, p.y] for p in self.visitors
                         if p.present(self.time)],
        })))


def main():
    """Run the simulated robot."""
    rclpy.init()
    node = GallerySim()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
