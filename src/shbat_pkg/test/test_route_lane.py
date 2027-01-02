"""The planner must stay on the approved route during a routed trip."""

from types import SimpleNamespace

from nav_msgs.msg import OccupancyGrid
import numpy as np
from rclpy.time import Time
from shbat_pkg.operator_backend import OperatorBackend
from shbat_pkg.route_lane import lane_cells


def test_only_the_lane_stays_open_and_no_go_strips_survive():
    original = np.zeros((40, 60), dtype=np.int8)
    original[20, 30] = 100
    cells = np.array(lane_cells(
        original.ravel(), 60, 40, 0.1, -1.0, -1.0,
        [(0.0, 1.0), (4.0, 1.0)], half_width=0.5)).reshape(40, 60)
    assert cells[20, 20] == 0
    assert cells[20, 30] == 100
    assert cells[35, 20] == 100
    assert cells[20, 58] == 100


def _backend(sent):
    backend = SimpleNamespace(
        no_go_mask=None, lane_stamp=None, lane_closed=False,
        mask_pub=SimpleNamespace(publish=sent.append),
        get_clock=lambda: SimpleNamespace(
            now=lambda: Time(seconds=5, nanoseconds=len(sent))))
    backend._set_lane = lambda: OperatorBackend._set_lane(backend)
    return backend


def test_lane_is_published_for_a_trip_and_the_whole_map_after_it():
    sent = []
    backend = _backend(sent)
    OperatorBackend._set_lane(backend, [(0.5, 0.5), (1.0, 0.5)])
    assert not sent  # this map has no mask, so there is no filter to feed

    mask = OccupancyGrid()
    mask.info.width, mask.info.height, mask.info.resolution = 100, 20, 0.1
    mask.data = [0] * 2000
    OperatorBackend._no_go_mask(backend, mask)
    OperatorBackend._set_lane(backend)
    assert not sent  # already open

    # A restarted backend reopens the map its predecessor may have closed.
    restarted = []
    new_backend = _backend(restarted)
    new_backend.lane_closed = True
    new_backend._set_lane = lambda: restarted.append('open')
    OperatorBackend._no_go_mask(new_backend, mask)
    assert restarted == ['open']

    OperatorBackend._set_lane(backend, [(0.5, 0.5), (1.0, 0.5)])
    assert max(sent[0].data) == 100
    OperatorBackend._no_go_mask(backend, sent[0])
    assert backend.no_go_mask is mask  # its own message is ignored
    OperatorBackend._set_lane(backend)
    assert max(sent[1].data) == 0
    OperatorBackend._set_lane(backend)
    assert len(sent) == 2
