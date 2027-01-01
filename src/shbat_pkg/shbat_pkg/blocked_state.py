"""Decide from Nav2 feedback whether an active goal is blocked."""

import math


class BlockedState:
    """Blocked from a new Nav2 recovery until the robot moves again."""

    def __init__(
        self, clear_distance: float = 0.3, give_up_after: float = 60.0
    ) -> None:
        """Set the distance that unblocks and the longest wait in seconds."""
        self.clear_distance = clear_distance
        self.give_up_after = give_up_after
        self.recoveries = 0
        self.blocked_at = None
        self.blocked_since = 0.0
        self.gave_up = False

    @property
    def blocked(self) -> bool:
        """Return whether the robot is currently held up."""
        return self.blocked_at is not None

    def update(
        self, recoveries: int, x: float, y: float, now: float = 0.0
    ) -> None:
        """Apply one feedback message."""
        if self.blocked and math.dist(
            self.blocked_at, (x, y)
        ) >= self.clear_distance:
            self.blocked_at = None
        if recoveries > self.recoveries and not self.blocked:
            self.blocked_at = (x, y)
            self.blocked_since = now
        self.recoveries = recoveries

    def should_give_up(self, now: float) -> bool:
        """Return True once when the robot has been blocked for too long."""
        if (
            self.gave_up or not self.blocked
            or now - self.blocked_since < self.give_up_after
        ):
            return False
        self.gave_up = True
        return True
