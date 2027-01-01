"""Check how the robot is configured to behave around people."""

from pathlib import Path
import xml.etree.ElementTree as ET

import pytest
import yaml

from shbat_pkg.blocked_state import BlockedState

PACKAGE = Path(__file__).resolve().parents[1]


@pytest.mark.parametrize('name', [
    'navigate_through_poses_smooth_replan.xml',
    'navigate_to_pose_replan_if_path_invalid.xml',
])
def test_trees_wait_without_spin_or_backup(name):
    root = ET.parse(PACKAGE / 'behavior_trees' / name).getroot()
    assert not list(root.iter('Spin')) + list(root.iter('BackUp'))
    outer = next(root.iter('RecoveryNode'))
    wait = next(root.iter('Wait'))
    assert int(outer.get('number_of_retries')) * float(
        wait.get('wait_duration')) > BlockedState().give_up_after


def test_monitor_slows_navigation_and_fits_doorways():
    config = yaml.safe_load(
        (PACKAGE / 'config' / 'collision_monitor_operator.yaml').read_text()
    )['collision_monitor']['ros__parameters']
    zone = config[config['polygons'][0]]
    assert zone['action_type'] == 'approach'
    assert 0.25 < zone['radius'] < 0.35


def test_gallery_speed_matches_in_controller_and_smoother():
    config = yaml.safe_load(
        (PACKAGE / 'config' / 'nav2_localization_overrides.yaml').read_text()
    )
    follow = config['controller_server']['ros__parameters']['FollowPath']
    smoother = config['velocity_smoother']['ros__parameters']
    assert follow['max_vel_x'] == follow['max_speed_xy'] == 0.3
    assert smoother['max_velocity'][0] == 0.3


def test_blocked_after_standing_still_until_it_moves_again():
    state = BlockedState()
    state.update(0.0, 0.0, 100.0)
    state.update(0.05, 0.0, 107.0)
    assert not state.blocked
    state.update(0.0, 0.05, 108.0)
    assert state.blocked
    state.update(0.1, 0.0, 109.0)
    assert state.blocked
    state.update(0.4, 0.0, 110.0)
    assert not state.blocked


def test_gives_up_once_after_a_minute_without_moving():
    state = BlockedState()
    state.update(0.0, 0.0, 100.0)
    state.update(0.1, 0.0, 159.0)
    assert not state.should_give_up(159.0)
    assert state.should_give_up(160.0)
    assert not state.should_give_up(161.0)


def test_moving_restarts_the_minute():
    state = BlockedState()
    state.update(0.0, 0.0, 100.0)
    state.update(0.5, 0.0, 150.0)
    state.update(0.5, 0.0, 190.0)
    assert not state.should_give_up(209.0)
    assert state.should_give_up(210.0)
