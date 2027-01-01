"""Focused tests for deterministic saved route-graph planning."""

from pathlib import Path

import pytest

from shbat_pkg.route_graph import (
    RouteNotFound,
    attach_to_route,
    nearest_waypoint_id,
    plan_route,
)
import yaml


WAYPOINTS = [
    {'id': 'a', 'x': 0.0, 'y': 0.0, 'enabled': True},
    {'id': 'b', 'x': 2.0, 'y': 0.0, 'enabled': True},
    {'id': 'c', 'x': 4.0, 'y': 0.0, 'enabled': True},
]


def test_chains_segments_for_any_connected_waypoint_pair():
    segments = [
        {
            'id': 'a-b',
            'from_waypoint_id': 'a',
            'to_waypoint_id': 'b',
            'bidirectional': True,
            'enabled': True,
            'via_points': [{'id': 'ab-via', 'x': 1.0, 'y': 0.5}],
        },
        {
            'id': 'b-c',
            'from_waypoint_id': 'b',
            'to_waypoint_id': 'c',
            'bidirectional': True,
            'enabled': True,
            'via_points': [{'id': 'bc-via', 'x': 3.0, 'y': -0.5}],
        },
    ]

    route = plan_route(WAYPOINTS, segments, 'a', 'c')

    assert [item['id'] for item in route] == ['ab-via', 'b', 'bc-via', 'c']


def test_bidirectional_segment_reverses_doorway_approach_points():
    segments = [{
        'id': 'door',
        'from_waypoint_id': 'a',
        'to_waypoint_id': 'b',
        'bidirectional': True,
        'enabled': True,
        'via_points': [
            {'id': 'inside', 'x': 0.5, 'y': 0.0},
            {'id': 'outside', 'x': 1.5, 'y': 0.0},
        ],
    }]

    route = plan_route(WAYPOINTS, segments, 'b', 'a')

    assert [item['id'] for item in route] == ['outside', 'inside', 'a']


def test_chooses_shorter_human_route_and_ignores_disabled_segment():
    segments = [
        {
            'id': 'direct-disabled',
            'from_waypoint_id': 'a',
            'to_waypoint_id': 'c',
            'enabled': False,
            'via_points': [],
        },
        {
            'id': 'a-b',
            'from_waypoint_id': 'a',
            'to_waypoint_id': 'b',
            'bidirectional': True,
            'enabled': True,
            'via_points': [],
        },
        {
            'id': 'b-c',
            'from_waypoint_id': 'b',
            'to_waypoint_id': 'c',
            'bidirectional': True,
            'enabled': True,
            'via_points': [],
        },
    ]

    assert [item['id'] for item in plan_route(
        WAYPOINTS, segments, 'a', 'c'
    )] == ['b', 'c']


def test_reports_disconnected_graph_and_finds_nearest_enabled_origin():
    assert nearest_waypoint_id(WAYPOINTS, 0.2, 0.1, 0.5) == 'a'
    assert nearest_waypoint_id(WAYPOINTS, 0.7, 0.0, 0.5) is None

    with pytest.raises(RouteNotFound, match='No enabled route'):
        plan_route(WAYPOINTS, [], 'a', 'c')


def test_directed_ring_reaches_every_waypoint_in_clockwise_order():
    waypoints = [
        {'id': str(index), 'x': float(index), 'y': 0.0, 'enabled': True}
        for index in range(1, 7)
    ]
    segments = []
    for source in range(1, 7):
        target = source + 1 if source < 6 else 1
        segments.append({
            'id': f'{source}-to-{target}',
            'from_waypoint_id': str(source),
            'to_waypoint_id': str(target),
            'bidirectional': False,
            'enabled': True,
            'via_points': [{
                'id': f'rp-{source:03d}',
                'x': float(source) + 0.5,
                'y': 0.0,
            }],
        })

    waypoint_ids = {item['id'] for item in waypoints}
    full_clockwise_route = plan_route(waypoints, segments, '1', '6')
    return_to_start = plan_route(waypoints, segments, '6', '1')

    assert [
        item['id'] for item in full_clockwise_route
        if item['id'] in waypoint_ids
    ] == ['2', '3', '4', '5', '6']
    assert [item['id'] for item in return_to_start] == ['rp-006', '1']

    for source in waypoint_ids:
        for target in waypoint_ids - {source}:
            assert plan_route(waypoints, segments, source, target)[-1]['id'] == target


def _corridor(bidirectional=True):
    return [{
        'id': 'a-c',
        'from_waypoint_id': 'a',
        'to_waypoint_id': 'c',
        'bidirectional': bidirectional,
        'enabled': True,
        'via_points': [
            {'id': 'v1', 'x': 1.0, 'y': 0.0},
            {'id': 'v2', 'x': 3.0, 'y': 0.0},
        ],
    }]


def test_dock_joins_the_nearest_route_line_in_both_directions():
    dock = {'id': 'dock', 'x': 2.0, 'y': 1.0, 'yaw': 0.5}
    nodes, links = attach_to_route(WAYPOINTS, _corridor(), dock, 1.5)

    leaving = plan_route(nodes, links, 'dock', 'c')
    returning = plan_route(nodes, links, 'c', 'dock')

    assert [item['id'] for item in leaving] == ['dock-join', 'v2', 'c']
    assert [item['id'] for item in returning] == ['v2', 'dock-join', 'dock']
    assert (leaving[0]['x'], leaving[0]['y']) == (2.0, 0.0)


def test_joining_keeps_one_way_segments_one_way():
    robot = {'id': 'robot', 'x': 2.0, 'y': 0.2}
    nodes, links = attach_to_route(
        WAYPOINTS, _corridor(bidirectional=False), robot, 1.5
    )

    route = plan_route(nodes, links, 'robot', 'c')

    assert [item['id'] for item in route] == ['robot-join', 'v2', 'c']
    with pytest.raises(RouteNotFound):
        plan_route(nodes, links, 'robot', 'a')


def test_poses_far_from_every_route_line_are_not_joined():
    far = {'id': 'robot', 'x': 2.0, 'y': 4.0}

    assert attach_to_route(WAYPOINTS, _corridor(), far, 1.5) is None


def test_joining_shared_lines_picks_the_one_towards_the_target():
    shared = {'id': 'v1', 'x': 1.0, 'y': 0.0}
    segments = [
        {
            'id': target,
            'from_waypoint_id': 'a',
            'to_waypoint_id': target,
            'bidirectional': True,
            'via_points': [shared],
        }
        for target in ('b', 'c')
    ]
    robot = {'id': 'robot', 'x': 0.5, 'y': 0.5}
    nodes, links = attach_to_route(WAYPOINTS, segments, robot, 1.5)

    for target in ('b', 'c'):
        route = plan_route(nodes, links, 'robot', target)
        assert [item['id'] for item in route][1:] == ['v1', target]


def test_joining_at_a_route_point_does_not_repeat_it():
    robot = {'id': 'robot', 'x': 1.0, 'y': 0.5}
    nodes, links = attach_to_route(WAYPOINTS, _corridor(), robot, 1.5)

    route = plan_route(nodes, links, 'robot', 'c')

    assert [item['id'] for item in route] == ['robot-join', 'v2', 'c']


def test_straight_tour_links_every_stop_without_detours():
    path = (
        Path(__file__).resolve().parents[3]
        / 'maps/waypoint_sets/gallerysq4/straight-tour.yaml'
    )
    if not path.is_file():
        pytest.skip('gallery maps are not in this checkout')
    data = yaml.safe_load(path.read_text(encoding='utf-8'))
    names = {
        item['id']: item['name']
        for item in data['waypoints'] if item['enabled']
    }

    passed = {}
    for source in names:
        for target in names:
            if source != target:
                route = plan_route(
                    data['waypoints'], data['segments'], source, target
                )
                assert route[-1]['id'] == target
                passed[names[source][-1] + names[target][-1]] = [
                    item['id'] for item in route[:-1] if item['id'] in names
                ]

    assert len(passed) == 30
    for trip in ('21', '12', '32', '23', '42', '24', '31', '13', '41', '14'):
        assert passed[trip] == []
