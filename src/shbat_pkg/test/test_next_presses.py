"""Non-motion tests for repeated Next presses in the SahaBot bridge."""

import threading
from types import SimpleNamespace

import shbat_pkg.api_bridge as api_bridge
from shbat_pkg.api_bridge import APIBridgeNode


def node_harness(just_arrived=False):
    """Construct only the fields used by navigate_next."""
    node = object.__new__(APIBridgeNode)
    node.operator_command_lock = threading.RLock()
    node.tour_lock = threading.RLock()
    node.tour = SimpleNamespace(
        next_station_id=lambda: 'station-2',
        just_arrived=lambda: just_arrived,
        status_dict=lambda: {},
    )
    node.sent = []
    node.refresh_tour_catalog = lambda: None

    def command(_command, station_id, **_kwargs):
        node.sent.append(station_id)
        return {'success': True}

    node.operator_patrol_command = command
    return node


def test_presses_during_a_press_are_dropped():
    """Ten presses while the first is being handled send one drive."""
    node = node_harness()
    send = node.operator_patrol_command
    extra = []

    def slow_command(*args, **kwargs):
        presses = [
            threading.Thread(target=lambda: extra.append(node.navigate_next()))
            for _ in range(9)
        ]
        for press in presses:
            press.start()
        for press in presses:
            press.join(5)
        return send(*args, **kwargs)

    node.operator_patrol_command = slow_command
    assert node.navigate_next() == {'success': True}
    assert node.sent == ['station-2']
    assert len(extra) == 9 and all(item['ignored'] for item in extra)


def test_press_left_over_from_the_drive_is_ignored_on_arrival():
    """Do not leave an exhibit the moment the robot reaches it."""
    node = node_harness(just_arrived=True)
    assert node.navigate_next()['ignored']
    assert node.sent == []


def test_unanswered_command_only_fails_when_the_robot_never_took_it():
    """Free the tour after a dead command, but not while it is driving."""
    for reported, fails in ((False, 1), (True, 0)):
        node = node_harness()
        failures = []
        node.tour = SimpleNamespace(
            state='goal_pending', goal_reported=reported,
            mark_failed=failures.append,
        )
        node._fail_unsent_goal(api_bridge.PatrolCommand.Request.NAVIGATE,
                               RuntimeError('timed out'))
        assert len(failures) == fails
