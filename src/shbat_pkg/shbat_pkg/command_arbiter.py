#!/usr/bin/env python3
"""Select one fresh velocity source and enforce the software E-stop lock."""

from dataclasses import dataclass, field
from typing import Dict

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.duration import Duration
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, String


@dataclass
class VelocitySource:
    """Last command and receipt time for one command source."""

    priority: int
    timeout: Duration
    command: Twist = field(default_factory=Twist)
    received_at: object = None


class CommandArbiter(Node):
    """Prioritize joystick, remote teleop, and Nav2 velocity commands."""

    def __init__(self) -> None:
        """Create source subscriptions and a fixed-rate safe output."""
        super().__init__('command_arbiter')
        # Timeouts must survive a change of the computer's clock.
        self.steady = Clock(clock_type=ClockType.STEADY_TIME)
        self.declare_parameter('publish_rate', 30.0)
        self.declare_parameter('joystick_timeout', 0.30)
        self.declare_parameter('remote_timeout', 0.25)
        self.declare_parameter('navigation_timeout', 0.50)
        self.declare_parameter('recovery_timeout', 0.25)

        self.sources: Dict[str, VelocitySource] = {
            'joystick': VelocitySource(
                100,
                Duration(
                    seconds=float(
                        self.get_parameter('joystick_timeout').value
                    )
                ),
            ),
            'remote': VelocitySource(
                80,
                Duration(
                    seconds=float(self.get_parameter('remote_timeout').value)
                ),
            ),
            'recovery': VelocitySource(
                90,
                Duration(
                    seconds=float(
                        self.get_parameter('recovery_timeout').value
                    )
                ),
            ),
            'navigation': VelocitySource(
                50,
                Duration(
                    seconds=float(
                        self.get_parameter('navigation_timeout').value
                    )
                ),
            ),
        }
        # Driving by itself needs these senses; people driving do not.
        self.declare_parameter('sensor_timeout', 0.6)
        self.sensor_timeout = Duration(
            seconds=float(self.get_parameter('sensor_timeout').value))
        self.sensor_seen = {'lidar': None, 'wheels': None}
        self.emergency_stop = False
        self.source_enabled = {
            'joystick': False,
            'remote': False,
            'navigation': True,
            'recovery': False,
        }
        command_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            depth=1,
        )
        output_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
            depth=1,
        )
        estop_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            depth=1,
        )

        for name, topic in (
            ('joystick', '/cmd_vel_joy'),
            ('remote', '/cmd_vel_remote'),
            ('recovery', '/cmd_vel_recovery'),
            ('navigation', '/cmd_vel_nav_smoothed'),
        ):
            self.create_subscription(
                Twist,
                topic,
                lambda message, source=name: self._command(source, message),
                command_qos,
            )
        self.create_subscription(
            Bool,
            '/emergency_stop',
            self._estop,
            estop_qos,
        )
        self.create_subscription(
            Bool,
            '/operator/local_joystick_active',
            lambda message: self._enable('joystick', message),
            10,
        )
        self.create_subscription(
            Bool,
            '/operator/remote_active',
            lambda message: self._enable('remote', message),
            10,
        )
        self.create_subscription(
            Bool,
            '/localization/recovery_active',
            lambda message: self._enable('recovery', message),
            estop_qos,
        )
        # raw: only the arrival matters, so skip decoding every scan.
        for name, message_type, topic in (
            ('lidar', LaserScan, '/scan'),
            ('wheels', Odometry, '/wheel_odom'),
        ):
            self.create_subscription(
                message_type,
                topic,
                lambda _raw, sensor=name: self._sensor(sensor),
                command_qos,
                raw=True,
            )
        self.output = self.create_publisher(
            Twist,
            '/cmd_vel',
            output_qos,
        )
        self.active_source = self.create_publisher(
            String,
            '/operator/active_velocity_source',
            10,
        )
        rate = float(self.get_parameter('publish_rate').value)
        self.create_timer(1.0 / rate, self._publish, clock=self.steady)

    def _command(self, source: str, message: Twist) -> None:
        """Record the latest command from a configured source."""
        state = self.sources[source]
        state.command = message
        state.received_at = self.steady.now()

    def _sensor(self, name: str) -> None:
        """Record that a sensor is alive."""
        self.sensor_seen[name] = self.steady.now()

    def _missing_sensor(self, now) -> str:
        """Return the first sensor that autonomous motion cannot do without."""
        for name, seen in self.sensor_seen.items():
            if seen is None or now - seen > self.sensor_timeout:
                return name
        return ''

    def _estop(self, message: Bool) -> None:
        """Track the latched software E-stop state."""
        self.emergency_stop = message.data

    def _enable(self, source: str, message: Bool) -> None:
        """Mark a source active while it owns velocity control."""
        self.source_enabled[source] = message.data

    def _publish(self) -> None:
        """Publish the highest-priority fresh command or a zero command."""
        selected_name = 'stopped'
        selected = Twist()
        if not self.emergency_stop:
            now = self.steady.now()
            if self.source_enabled['recovery']:
                allowed = ('recovery',)
            elif self.source_enabled['joystick']:
                allowed = ('joystick',)
            elif self.source_enabled['remote']:
                allowed = ('remote',)
            else:
                allowed = ('navigation',)
            fresh = [
                (state.priority, name, state)
                for name, state in self.sources.items()
                if name in allowed
                if state.received_at is not None and (
                    now - state.received_at <= state.timeout
                )
            ]
            if fresh:
                _priority, selected_name, state = max(fresh)
                missing = (
                    self._missing_sensor(now)
                    if selected_name in ('navigation', 'recovery') else ''
                )
                if missing:
                    selected_name = f'stopped: no {missing}'
                else:
                    selected = state.command

        self.output.publish(selected)
        self.active_source.publish(String(data=selected_name))


def main(args=None) -> None:
    """Run the command arbiter."""
    rclpy.init(args=args)
    node = CommandArbiter()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
