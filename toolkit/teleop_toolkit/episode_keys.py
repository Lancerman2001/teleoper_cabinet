"""Fresh, release-gated left-controller actions for episode recording only.

This module has no hardware imports. Timestamps identify XR input samples;
``pc_read_ns`` is the PC monotonic receipt time used for the age check.
"""
from __future__ import annotations

import math
import time


class EpisodeKeys:
    def __init__(self, *, timeout_ms=250, press_threshold=.55, release_threshold=.2,
                 start_hold_ms=1000):
        self.timeout_ns = int(float(timeout_ms) * 1_000_000)
        self.press_threshold = float(press_threshold)
        self.release_threshold = float(release_threshold)
        if self.timeout_ns <= 0 or not 0 <= self.release_threshold < self.press_threshold <= 1:
            raise ValueError("Invalid episode input timeout/thresholds")
        if (isinstance(start_hold_ms, bool) or not isinstance(start_hold_ms, (int, float))
                or not math.isfinite(start_hold_ms) or not 500 <= start_hold_ms <= 3000):
            raise ValueError("Recording start hold must be 500..3000 ms")
        self.start_hold_ns = round(start_hold_ms * 1_000_000)
        self._start_pressed_ns = None
        self._start_qualified_ns = None
        self.armed = False
        self.last_timestamp_ns = None
        self.last_fresh_pc_ns = None
        self.previous = dict.fromkeys(("grip", "trigger", "x", "y"), False)
        self._disarm_reason = "startup"

    def _clear_start(self):
        self._start_pressed_ns = self._start_qualified_ns = None

    @property
    def start_pending(self):
        return self._start_pressed_ns is not None

    @property
    def start_release_required(self):
        return self._start_qualified_ns is not None

    def _disarm(self, reason, now):
        self._clear_start()
        changed = self.armed or reason != self._disarm_reason
        self.armed = False
        self._disarm_reason = reason
        return [{"kind": "input_disarmed", "reason": reason, "timestamp_ns": now}] if changed else []

    def disarm(self, reason="external_reset", *, now_ns=None):
        """Require a later real release without resetting timestamp replay checks."""
        now = time.monotonic_ns() if now_ns is None else int(now_ns)
        self.previous = dict.fromkeys(self.previous, False)
        return self._disarm(reason, now)

    def update(self, controls, state="IDLE", *, now_ns=None):
        """Return consumed actions; held, stale and busy inputs never queue.

        STOP takes precedence even if Grip/X/Y are pressed in the same sample.
        A release sample after startup/reset/invalid input/timeout only arms the
        gate; it cannot also issue an action.
        """
        now = time.monotonic_ns() if now_ns is None else int(now_ns)
        events = []
        if state != "IDLE":
            self._clear_start()
        if self.last_fresh_pc_ns is not None and now - self.last_fresh_pc_ns > self.timeout_ns:
            events.extend(self._disarm("input_timeout", now))
        if controls is None:
            return events
        try:
            if not isinstance(controls, dict) or controls.get("valid") is not True:
                raise ValueError("invalid input")
            stamp, received = controls["timestamp_ns"], controls["pc_read_ns"]
            if (isinstance(stamp, bool) or isinstance(received, bool)
                    or not isinstance(stamp, int) or not isinstance(received, int)
                    or stamp <= 0 or received <= 0 or not 0 <= now - received <= self.timeout_ns):
                raise ValueError("invalid input time")
            values = {k: float(controls[k]) for k in ("grip", "trigger", "x", "y")}
            if not all(math.isfinite(v) and 0 <= v <= 1 for v in values.values()):
                raise ValueError("invalid button value")
        except (KeyError, TypeError, ValueError, OverflowError):
            return events + self._disarm("invalid_input", now)
        if self.last_timestamp_ns is not None:
            if stamp == self.last_timestamp_ns:
                return events
            if stamp < self.last_timestamp_ns:
                self.last_timestamp_ns = stamp
                self.last_fresh_pc_ns = received
                return events + self._disarm("timestamp_reset_or_old", now)
        self.last_timestamp_ns = stamp
        self.last_fresh_pc_ns = received
        pressed = {}
        for key, value in values.items():
            pressed[key] = (True if value >= self.press_threshold else
                            False if value <= self.release_threshold else self.previous[key])
        released = all(value <= self.release_threshold for value in values.values())
        # A fresh valid STOP is a conservative recording-only action. Keep it
        # available after a loss of input even while START/X await a full real
        # release. Duplicate/old/expired samples were already rejected above.
        if pressed["trigger"] and state in ("STARTING", "RECORDING"):
            self._clear_start()
            self.previous = pressed
            return events + [{"kind": "stop", "timestamp_ns": now,
                              "input_timestamp_ns": stamp, "pc_read_ns": received,
                              "bypassed_start_release_gate": not self.armed}]
        if not self.armed:
            self.previous = pressed
            if released:
                self.armed = True
                self._disarm_reason = None
                events.append({"kind": "input_ready", "timestamp_ns": now})
            return events
        edges = {key for key in pressed if pressed[key] and not self.previous[key]}
        self.previous = pressed
        common = {"timestamp_ns": now, "input_timestamp_ns": stamp, "pc_read_ns": received}
        if pressed["trigger"]:
            self._clear_start()
            if "trigger" in edges and state in ("STARTING", "RECORDING"):
                return events + [dict(common, kind="stop")]
            return events + ([dict(common, kind="ignored", reason="stop_priority", keys=sorted(edges))] if edges else [])
        if sum(pressed.values()) > 1:
            self._clear_start()
            return events + ([dict(common, kind="ignored", reason="conflicting_keys", keys=sorted(edges))] if edges else [])
        if self.start_pending:
            if state != "IDLE":
                self._clear_start()
                return events + [dict(common, kind="ignored", reason="busy", keys=["grip"])]
            if pressed["grip"]:
                # Only a progressing, fresh pressed sample can qualify a hold.
                # A late release, repeated timestamp or paused process cannot.
                if not self.start_release_required and received - self._start_pressed_ns >= self.start_hold_ns:
                    self._start_qualified_ns = received
                    return events + [dict(common, kind="start_hold_ready",
                        hold_duration_ms=(received-self._start_pressed_ns)/1e6)]
                return events
            qualified = self.start_release_required
            observed_ms = (received-self._start_pressed_ns)/1e6
            held_ms = (self._start_qualified_ns-self._start_pressed_ns)/1e6 if qualified else 0
            self._clear_start()
            if qualified and released:
                return events + [dict(common, kind="start", confirmation="long_hold_then_release",
                                      hold_duration_ms=held_ms)]
            return events + [dict(common, kind="ignored", reason="start_hold_cancelled",
                                  observed_grip_duration_ms=observed_ms, keys=["grip"])]
        if not edges:
            return events
        if "grip" in edges or "x" in edges:
            if state != "IDLE":
                return events + [dict(common, kind="ignored", reason="busy", keys=sorted(edges))]
            if "grip" in edges:
                self._start_pressed_ns = received
                return events + [dict(common, kind="start_hold_started", required_hold_ms=self.start_hold_ns/1e6)]
            return events + [dict(common, kind="cycle_mode")]
        if "y" in edges:
            events.append(dict(common, kind="ignored", reason="y_reserved", keys=["y"]))
        return events
