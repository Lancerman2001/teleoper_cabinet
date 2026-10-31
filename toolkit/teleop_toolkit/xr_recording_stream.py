"""Infer recording input epochs from cached SDK timestamps, without devices.

An epoch is evidence of resumed or reset input, not a VR socket/session ID.
Short reconnects with continuously advancing timestamps cannot be detected.
Button validity is deliberately independent of this stream lifecycle.
"""
from __future__ import annotations

import math
from numbers import Integral
import time


def _positive_integer(value):
    return (int(value) if isinstance(value, Integral) and not isinstance(value, bool)
            and value > 0 else None)


class XRRecordingStream:
    """Track timestamp progress; no SDK, transport, robot or camera calls.

    A first timestamp is only a baseline. A subsequent increase establishes an
    online stream. Two increasing timestamps below the old high-water mark
    confirm a reset, so one reordered frame cannot reset a recording mode.
    """

    def __init__(self, timeout_ms=1000):
        if (isinstance(timeout_ms, bool) or not isinstance(timeout_ms, (int, float))
                or not math.isfinite(timeout_ms) or timeout_ms <= 0):
            raise ValueError("XR recording stream timeout must be finite and positive")
        self.timeout_ns = int(timeout_ms * 1_000_000)
        if self.timeout_ns <= 0:
            raise ValueError("XR recording stream timeout must be at least one nanosecond")
        self.online = False
        self.generation = 0
        self.last_progress_ns = None
        self._high_watermark = None
        self._last_receipt_ns = None
        self._reset_candidate = None

    def _event(self, kind, reason, now, stamp):
        return dict(kind=kind, reason=reason, generation=self.generation,
                    timestamp_ns=now, source_timestamp_ns=stamp)

    def _connect(self, reason, now, stamp, receipt):
        self.online = True
        self.generation += 1
        self.last_progress_ns = receipt
        self._high_watermark = stamp
        self._reset_candidate = None
        return self._event("connected", reason, now, stamp)

    def update(self, controls, now_ns=None):
        """Return lifecycle events, including timeouts when controls is None.

        Fresh PC receipt time bounds timestamp evidence. Repeated timestamps
        never renew that evidence. Bad button values and ``valid=False`` do not
        affect lifecycle detection when the raw timestamp remains usable.
        """
        now = time.monotonic_ns() if now_ns is None else int(now_ns)
        events = []
        if (self.online and self.last_progress_ns is not None
                and now - self.last_progress_ns >= self.timeout_ns):
            events.append(self._event("disconnected", "stream_timeout", now, self._high_watermark))
            self.online = False
        if (self._reset_candidate is not None
                and now - self._reset_candidate[1] >= self.timeout_ns):
            self._reset_candidate = None
        if not isinstance(controls, dict):
            return events
        stamp = _positive_integer(controls.get("stream_timestamp_ns", controls.get("timestamp_ns")))
        receipt = _positive_integer(controls.get("stream_pc_read_ns", controls.get("pc_read_ns")))
        if (stamp is None or receipt is None or not 0 <= now - receipt <= self.timeout_ns
                or self._last_receipt_ns is not None and receipt < self._last_receipt_ns):
            return events
        self._last_receipt_ns = receipt
        if self._high_watermark is None:
            self._high_watermark = stamp
            return events
        if stamp >= self._high_watermark:
            self._reset_candidate = None
            if stamp == self._high_watermark:
                return events
            self._high_watermark = stamp
            self.last_progress_ns = receipt
            if not self.online:
                reason = "stream_started" if self.generation == 0 else "stream_resumed"
                events.append(self._connect(reason, now, stamp, receipt))
            return events
        candidate = self._reset_candidate
        if candidate is not None and stamp > candidate[0]:
            if self.online:
                events.append(self._event("disconnected", "timestamp_reset_confirmed", now,
                                          self._high_watermark))
                self.online = False
            events.append(self._connect("timestamp_reset_confirmed", now, stamp, receipt))
        elif candidate is None or stamp < candidate[0]:
            self._reset_candidate = (stamp, receipt)
        return events
