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
        wait.get('wait_duration')) >= 120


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


def test_blocked_until_the_robot_moves_again():
    state = BlockedState()
    state.update(0, 0.0, 0.0)
    assert not state.blocked
    state.update(1, 1.0, 0.0)
    assert state.blocked
    state.update(1, 1.1, 0.0)
    assert state.blocked
    state.update(1, 1.4, 0.0)
    assert not state.blocked
