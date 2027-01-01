"""Decide from Nav2 feedback whether an active goal is blocked."""

import math


class BlockedState:
    """Blocked from a new Nav2 recovery until the robot moves again."""

    def __init__(self, clear_distance: float = 0.3) -> None:
        """Set how far the robot must move to count as unblocked."""
        self.clear_distance = clear_distance
        self.recoveries = 0
        self.blocked_at = None

    @property
    def blocked(self) -> bool:
        """Return whether the robot is currently held up."""
        return self.blocked_at is not None

    def update(self, recoveries: int, x: float, y: float) -> None:
        """Apply one feedback message."""
        if recoveries > self.recoveries:
            self.blocked_at = (x, y)
        elif self.blocked_at is not None and math.dist(
            self.blocked_at, (x, y)
        ) >= self.clear_distance:
            self.blocked_at = None
        self.recoveries = recoveries
