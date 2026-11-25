"""Confirm feedback stability after a stop request; never sends device commands.

Stability means joint variation within a stated tolerance, not certified zero
velocity. Fresh host timestamps cannot prove that an SDK returned fresh sensor
data; callers should supply each feedback read's timestamp when available.
"""
from collections import deque
import math

import numpy as np


MAX_STOP_CONFIRMATION_TIMEOUT_S = 2.5


def _timestamp(value, label):
    if isinstance(value, bool) or not isinstance(value, (int, np.integer)) or value < 0:
        raise ValueError(f"{label} must be a nonnegative monotonic nanosecond integer")
    return int(value)


def _joints(value):
    if isinstance(value, (list, tuple)) and any(isinstance(x, (bool, np.bool_)) for x in value):
        raise ValueError("stop feedback must contain six finite joint angles")
    array = np.asarray(value)
    if array.shape != (6,) or array.dtype.kind not in "iuf":
        raise ValueError("stop feedback must contain six finite joint angles")
    result = array.astype(float, copy=True)
    if not np.isfinite(result).all():
        raise ValueError("stop feedback must contain six finite joint angles")
    return result


class StopMonitor:
    """A fresh, continuous >=120 ms feedback window confirms a requested stop.

    ``request`` and ``observe`` return event lists. Repeated requests keep the
    first request's deadline and initial joints. Failure emits one
    ``stop_unconfirmed`` event, clears pending and latches ``failure``; the
    caller must fault the runtime rather than resume commands.
    """

    def __init__(self, *, stable_window_s=.12, stable_range_deg=.02,
                 timeout_s=1., min_samples=3, max_sample_gap_s=.08,
                 max_sample_age_s=.08):
        for name, value in (("stable_window_s", stable_window_s),
                            ("stable_range_deg", stable_range_deg),
                            ("timeout_s", timeout_s),
                            ("max_sample_gap_s", max_sample_gap_s),
                            ("max_sample_age_s", max_sample_age_s)):
            if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value) or value <= 0:
                raise ValueError(f"{name} must be finite and positive")
        if stable_window_s < .12 or not 0 < stable_range_deg <= .02:
            raise ValueError("stop confirmation requires >=120 ms and <=0.02 degree variation")
        if not stable_window_s < timeout_s <= MAX_STOP_CONFIRMATION_TIMEOUT_S:
            raise ValueError("stop timeout must exceed the stability window and be <=2.5 seconds")
        if type(min_samples) is not int or min_samples < 3:
            raise ValueError("stop confirmation requires at least three independent samples")
        self.window_ns = round(stable_window_s * 1e9)
        self.range_deg = float(stable_range_deg)
        self.timeout_ns = round(timeout_s * 1e9)
        self.min_samples = min_samples
        self.max_gap_ns = round(max_sample_gap_s * 1e9)
        self.max_age_ns = round(max_sample_age_s * 1e9)
        self.pending = False
        self.failure = None
        self.requested_ns = self.deadline_ns = self.last_now_ns = None
        self.feedback_not_before_ns = None
        self.initial_joint_deg = self.last_joint_deg = None
        self._samples = deque()
        self._last_sample_ns = None
        self._drift = np.zeros(6)
        self._observations = self._ignored = self._window_resets = 0
        self._last_ignored_reason = None

    def _event(self, name, now_ns, **extra):
        return dict(event=name, pc_monotonic_ns=now_ns,
                    requested_monotonic_ns=self.requested_ns,
                    deadline_monotonic_ns=self.deadline_ns,
                    confirmation_timeout_ms=self.timeout_ns / 1e6,
                    feedback_not_before_ns=self.feedback_not_before_ns,
                    elapsed_ms=(now_ns - self.requested_ns) / 1e6,
                    initial_joint_deg=None if self.initial_joint_deg is None else self.initial_joint_deg.tolist(),
                    last_joint_deg=None if self.last_joint_deg is None else self.last_joint_deg.tolist(),
                    max_joint_drift_deg=float(self._drift.max()),
                    joint_drift_per_joint_deg=self._drift.tolist(),
                    observation_count=self._observations, ignored_observations=self._ignored,
                    last_ignored_reason=self._last_ignored_reason,
                    stable_window_min_ms=self.window_ns / 1e6,
                    stable_range_limit_deg=self.range_deg,
                    min_independent_samples=self.min_samples,
                    max_sample_gap_ms=self.max_gap_ns / 1e6,
                    max_sample_age_ms=self.max_age_ns / 1e6,
                    window_resets=self._window_resets, **extra)

    def _fail(self, reason, now_ns, error=None):
        self.failure = error or reason
        self.pending = False
        return [self._event("stop_unconfirmed", now_ns, reason=reason, error=self.failure)]

    def request(self, now_ns, initial_joint_deg=None):
        now_ns = _timestamp(now_ns, "now_ns")
        initial = None if initial_joint_deg is None else _joints(initial_joint_deg)
        if self.failure is not None:
            raise RuntimeError(f"Stop confirmation previously failed: {self.failure}")
        if self.pending:
            if now_ns < self.last_now_ns:
                return self._fail("nonmonotonic_time", self.last_now_ns)
            self.last_now_ns = now_ns
            return self._fail("timeout", now_ns) if now_ns >= self.deadline_ns else []
        self.pending = True
        self.requested_ns, self.deadline_ns = now_ns, now_ns + self.timeout_ns
        self.feedback_not_before_ns = now_ns
        self.last_now_ns = now_ns
        self.initial_joint_deg = initial
        self.last_joint_deg = None
        self._samples.clear()
        self._last_sample_ns = None
        self._drift = np.zeros(6)
        self._observations = self._ignored = self._window_resets = 0
        self._last_ignored_reason = None
        return [self._event("stop_requested", now_ns)]

    def acknowledge(self, acknowledged_ns):
        """Require the stability window after ACK without extending the deadline."""
        acknowledged_ns = _timestamp(acknowledged_ns, 'acknowledged_ns')
        if not self.pending:
            return []
        if acknowledged_ns < self.last_now_ns:
            return self._fail('invalid_stop_ack_timestamp', self.last_now_ns)
        self.last_now_ns = acknowledged_ns
        self.feedback_not_before_ns = max(self.feedback_not_before_ns, acknowledged_ns)
        if self._samples:
            self._samples.clear()
            self._window_resets += 1
        return self._fail('timeout', acknowledged_ns) if acknowledged_ns >= self.deadline_ns else []

    def observe(self, joint_deg, now_ns, *, sample_timestamp_ns=None):
        if not self.pending:
            return []
        try:
            now_ns = _timestamp(now_ns, "now_ns")
            sample_ns = now_ns if sample_timestamp_ns is None else _timestamp(sample_timestamp_ns, "sample_timestamp_ns")
            joints = _joints(joint_deg)
        except (ValueError, TypeError, OverflowError) as exc:
            return self._fail("invalid_feedback", self.last_now_ns, str(exc))
        if now_ns < self.last_now_ns:
            return self._fail("nonmonotonic_time", self.last_now_ns)
        self.last_now_ns = now_ns
        if sample_ns > now_ns:
            return self._fail("future_feedback_timestamp", now_ns)
        ignored = None
        if sample_ns < self.requested_ns:
            ignored = "feedback_before_stop_request"
        elif sample_ns < self.feedback_not_before_ns:
            ignored = "feedback_before_stop_ack"
        elif now_ns - sample_ns > self.max_age_ns:
            ignored = "stale_feedback"
        elif self._last_sample_ns is not None and sample_ns <= self._last_sample_ns:
            ignored = "non_increasing_feedback_timestamp"
        if ignored is not None:
            self._ignored += 1
            self._last_ignored_reason = ignored
            self._samples.clear()
            self._window_resets += 1
            return self._fail("timeout", now_ns) if now_ns >= self.deadline_ns else []
        if self._last_sample_ns is not None and sample_ns - self._last_sample_ns > self.max_gap_ns:
            self._samples.clear()
            self._window_resets += 1
        self._last_sample_ns = sample_ns
        if self.initial_joint_deg is None:
            self.initial_joint_deg = joints.copy()
        self.last_joint_deg = joints
        self._drift = np.maximum(self._drift, np.abs(joints - self.initial_joint_deg))
        self._observations += 1
        # A late sample cannot turn an already expired confirmation into success.
        if now_ns >= self.deadline_ns:
            return self._fail("timeout", now_ns)
        self._samples.append((sample_ns, joints))
        cutoff = sample_ns - self.window_ns
        # Keep the nearest sample at/before the window start. Dropping every
        # older sample would make irregular sampling spans perpetually <120 ms.
        while len(self._samples) >= 2 and self._samples[1][0] <= cutoff:
            self._samples.popleft()
        span_ns = sample_ns - self._samples[0][0]
        if len(self._samples) < self.min_samples or span_ns < self.window_ns:
            return []
        joint_range = np.ptp(np.stack([q for _, q in self._samples]), axis=0)
        if float(joint_range.max()) > self.range_deg + 1e-12:
            return []
        self.pending = False
        return [self._event("stop_confirmed", now_ns,
                           confirmed_sample_timestamp_ns=sample_ns,
                           window_duration_ms=span_ns / 1e6,
                           window_sample_count=len(self._samples),
                           joint_range_deg=joint_range.tolist(),
                           max_joint_range_deg=float(joint_range.max()))]
