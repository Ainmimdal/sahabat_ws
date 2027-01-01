"""Decide from Nav2 feedback whether an active goal is blocked."""

import math


class BlockedState:
    """
    Blocked once the robot has stood still for a while, until it moves.

    Nav2's recovery count is not used: beside a person the controller can turn
    left and right for minutes without one, and a full turn takes 7 s.
    """

    def __init__(
        self, clear_distance: float = 0.3, give_up_after: float = 60.0,
        still_after: float = 8.0,
    ) -> None:
        """Set the distance that unblocks and the waits in seconds."""
        self.clear_distance = clear_distance
        self.give_up_after = give_up_after
        self.still_after = still_after
        self.stood_at = None
        self.stood_since = 0.0
        self.blocked = False
        self.gave_up = False

    def update(self, x: float, y: float, now: float) -> None:
        """Apply one feedback message."""
        if self.stood_at is None or math.dist(
            self.stood_at, (x, y)
        ) >= self.clear_distance:
            self.stood_at = (x, y)
            self.stood_since = now
            self.blocked = False
        if now - self.stood_since >= self.still_after:
            self.blocked = True

    def should_give_up(self, now: float) -> bool:
        """Return True once when the robot has been blocked for too long."""
        if (
            self.gave_up or not self.blocked
            or now - self.stood_since < self.give_up_after
        ):
            return False
        self.gave_up = True
        return True
