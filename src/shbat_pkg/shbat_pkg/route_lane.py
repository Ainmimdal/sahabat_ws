"""Close the map outside the lane around one approved route."""

from array import array
import math

import numpy as np

LANE_HALF_WIDTH = 1.5


def lane_cells(
    cells, width, height, resolution, origin_x, origin_y, points,
    half_width=LANE_HALF_WIDTH,
):
    """
    Return mask cells with everything off the lane set to 100 (no-go).

    points: (x, y) along the route, starting at the robot. Cells in the lane
    keep the value of the original no-go mask.
    """
    original = np.asarray(cells, dtype=np.int8).reshape(height, width)
    inside = np.zeros((height, width), dtype=bool)
    for (ax, ay), (bx, by) in zip(points, points[1:]):
        left = math.floor((min(ax, bx) - half_width - origin_x) / resolution)
        right = math.ceil((max(ax, bx) + half_width - origin_x) / resolution)
        low = math.floor((min(ay, by) - half_width - origin_y) / resolution)
        high = math.ceil((max(ay, by) + half_width - origin_y) / resolution)
        left, low = max(0, left), max(0, low)
        right, high = min(width, right), min(height, high)
        if left >= right or low >= high:
            continue
        x = origin_x + (np.arange(left, right) + 0.5) * resolution - ax
        y = origin_y + (np.arange(low, high)[:, None] + 0.5) * resolution - ay
        dx, dy = bx - ax, by - ay
        length = dx * dx + dy * dy
        along = (x * dx + y * dy) / length if length > 0.0 else x * 0.0 + y * 0
        along = np.clip(along, 0.0, 1.0)
        inside[low:high, left:right] |= (
            (x - along * dx) ** 2 + (y - along * dy) ** 2 <= half_width ** 2)
    return array('b', np.where(inside, original, 100).astype(np.int8).tobytes())
