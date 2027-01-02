"""The robot must stop, say so and recover when a signal disappears."""

from types import SimpleNamespace

from geometry_msgs.msg import Twist
import rclpy
from rclpy.time import Time
from sahabat_interfaces.msg import OperatorStatus
from shbat_pkg.base_controller import BaseController
from shbat_pkg.command_arbiter import CommandArbiter
from shbat_pkg.operator_backend import OperatorBackend


def _clock(seconds):
    return SimpleNamespace(now=lambda: Time(nanoseconds=int(seconds[0] * 1e9)))


def _arbiter_output(seconds, sources=(), feed=('lidar', 'wheels')):
    """Publish once, `seconds` after the sensors in `feed` were last seen."""
    node = CommandArbiter()
    now = [10.0]
    sent = []
    node.get_clock = lambda: _clock(now)
    node.output = SimpleNamespace(publish=lambda m: sent.append(m.linear.x))
    node.active_source = SimpleNamespace(
        publish=lambda m: sent.append(m.data))
    for name in feed:
        node._sensor(name)
    now[0] += seconds
    for name in sources:
        node.source_enabled[name] = True
    command = Twist()
    command.linear.x = 0.3
    for name in node.sources:
        node._command(name, command)
    node._publish()
    node.destroy_node()
    return sent


def test_navigation_stops_without_lidar_or_wheels_but_people_can_drive():
    rclpy.init()
    try:
        assert _arbiter_output(0.1) == [0.3, 'navigation']
        assert _arbiter_output(0.1, feed=('wheels',)) == [
            0.0, 'stopped: no lidar']
        assert _arbiter_output(0.1, feed=('lidar',)) == [
            0.0, 'stopped: no wheels']
        assert _arbiter_output(1.0) == [0.0, 'stopped: no lidar']
        assert _arbiter_output(1.0, ('remote',)) == [0.3, 'remote']
        assert _arbiter_output(1.0, ('joystick',)) == [0.3, 'joystick']
    finally:
        rclpy.shutdown()


class _Driver:
    def __init__(self, calls):
        self.calls = calls
        self.offline = 250

    def set_rpm(self, left, right):
        self.calls.append(('rpm', left, right))

    def close(self):
        self.calls.append('close')

    def disable_motor(self):
        self.calls.append('disable')

    def get_offline_time(self):
        return self.offline

    def set_offline_time(self, value):
        self.offline = value


def _controller(calls, seconds):
    logs = []
    controller = SimpleNamespace(
        driver=_Driver(calls), read_failures=0, first_read_failure=None,
        emergency_stopped=False, target_linear_vel=0.3,
        target_angular_vel=0.1, driver_offline_time=1000, logs=logs,
        last_cmd_vel_time=Time(nanoseconds=0), cmd_vel_timeout=0.5,
        get_clock=lambda: _clock(seconds),
        get_logger=lambda: SimpleNamespace(
            info=logs.append, warn=logs.append, error=logs.append,
            debug=logs.append),
        _require_modbus_success=lambda _result, _what: None,
    )
    controller.stop_motors = lambda: calls.append('stop')
    return controller


def test_dead_motor_link_is_dropped_then_reopened_standing_still():
    calls, seconds = [], [0.0]
    controller = _controller(calls, seconds)
    for seconds[0] in (0.0, 1.0, 1.9):
        BaseController._read_failed(controller, 'no answer')
    assert controller.driver is not None
    seconds[0] = 2.1
    BaseController._read_failed(controller, 'no answer')
    assert controller.driver is None
    assert calls == [('rpm', 0, 0), 'close']

    controller.emergency_stopped = True
    controller._init_driver = lambda: setattr(
        controller, 'driver', _Driver(calls))
    BaseController.reconnect(controller)
    assert controller.read_failures == 0
    assert controller.target_linear_vel == 0.0
    assert calls[2:] == ['stop', 'disable']


def test_drive_offline_time_is_set_and_a_refusal_is_reported():
    controller = _controller([], [0.0])
    BaseController._set_offline_time(controller)
    assert controller.driver.offline == 1000
    assert 'was 250 ms' in controller.logs[-1]
    controller.driver.offline = 250
    controller.driver.set_offline_time = lambda _value: None
    BaseController._set_offline_time(controller)
    assert 'did not accept' in controller.logs[-1]


def test_watchdog_keeps_trying_until_the_stop_is_sent():
    calls = []
    controller = _controller(calls, [5.0])

    def broken(_left, _right):
        raise IOError('unplugged')

    working = controller.driver.set_rpm
    controller.driver.set_rpm = broken
    BaseController.watchdog_callback(controller)
    assert controller.target_linear_vel == 0.3
    controller.driver.set_rpm = working
    BaseController.watchdog_callback(controller)
    assert calls == [('rpm', 0, 0)]
    assert controller.target_linear_vel == 0.0


def test_status_names_the_lost_signal():
    backend = SimpleNamespace(
        estop_active=False, motor_reported=False, motor_enabled=False,
        mode=OperatorStatus.MODE_LOCALIZATION,
        battery_percentage=float('nan'))

    def problem(scan):
        return OperatorBackend._diagnostic(backend, scan)

    assert problem(True) == ''
    assert problem(False) == 'Lidar signal lost; navigation stopped'
    backend.mode = OperatorStatus.MODE_IDLE
    assert problem(False) == ''
    backend.motor_reported = True
    assert problem(True) == 'Motors not responding'


def test_status_warns_about_the_battery_only_when_it_is_known():
    backend = SimpleNamespace(
        estop_active=False, motor_reported=False, motor_enabled=False,
        mode=OperatorStatus.MODE_IDLE, battery_percentage=float('nan'))
    expected = {
        float('nan'): '', 31.0: '', 30.0: 'Battery low: 30%',
        12.4: 'Battery critical: 12%'}
    for level, text in expected.items():
        backend.battery_percentage = level
        assert OperatorBackend._diagnostic(backend, True) == text
