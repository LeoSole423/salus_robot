"""Timing policy for pausing autonomy after continuous link loss."""

from dataclasses import dataclass


LINK_LOSS_PAUSE_AFTER_S = 15 * 60


@dataclass(frozen=True, slots=True)
class LinkLossPause:
    disconnected_since_s: float | None = None
    paused: bool = False

    def observe(self, *, connected: bool, now_s: float) -> "LinkLossPause":
        """Update from a connectivity observation on a monotonic clock."""
        if self.paused:
            return self
        if connected:
            return LinkLossPause()
        since = self.disconnected_since_s
        if since is None:
            since = now_s
        return LinkLossPause(since, now_s - since >= LINK_LOSS_PAUSE_AFTER_S)
