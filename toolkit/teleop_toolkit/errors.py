"""Shared control exceptions independent of hardware adapters."""


class RearmEvidenceExpired(PermissionError):
    """Valid proof aged out; keep the write latch and collect a newer proof."""

    def __init__(self, *, sample_timestamp_ns, checked_at_ns, max_age_ns=80_000_000):
        self.sample_timestamp_ns = sample_timestamp_ns
        self.checked_at_ns = checked_at_ns
        self.age_ns = checked_at_ns - sample_timestamp_ns
        self.max_age_ns = max_age_ns
        super().__init__(
            f"Rearm stability evidence expired: age {self.age_ns / 1e6:.6f} ms "
            f"exceeds {max_age_ns / 1e6:g} ms; arm remains stopped")
