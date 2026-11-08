"""Operator stop latch. Pure decisions; no SDK, sockets or actuator calls.

Stopping is allowed without a tracked pose. Resetting needs later, progressing
released controls, fresh stop evidence and a separate Trigger press. Neither
reconnection nor releasing Grip/Trigger clears this latch.
"""
from __future__ import annotations

import math


class OperatorExitRequested(Exception):
    """Stop has been requested; finish normal monitored session cleanup."""


class OperatorCommandInterrupted(Exception):
    """A stop arrived after planning but before actuator dispatch."""


class OperatorButtons:
    def __init__(self, config):
        self.grip_threshold = config['control']['grip_threshold']
        self.trigger_on = config['alignment']['trigger_on']
        self.trigger_off = config['alignment']['trigger_off']
        self.deadzone = config['control'].get('fine', {}).get('deadzone', .15)
        self.timeout_ns = round(config['safety']['xr_timeout_ms'] * 1e6)
        self.armed = self.ever_valid = self.latched = self.exit_requested = False
        self.released = self.reset_requested = self._stop_pending = False
        self.last_stamp = self.last_progress_ns = None
        self.reason = None
        self.status = 'operator_controls_wait_release'
        self.sample = None
        self._trigger_released = False
        self._events = []
        self.trigger_stop_verified = False

    @property
    def blocked(self):
        return self.latched or not self.armed

    def _trip(self, reason, now_ns, *, exit_requested=False):
        if not self.latched:
            self.latched = self._stop_pending = True
            self.released = self.reset_requested = False
            self.reason = reason
            self._events.append(dict(event='operator_stop_requested', reason=reason,
                                     pc_monotonic_ns=now_ns))
        if exit_requested and not self.exit_requested:
            self.exit_requested = True
            self._events.append(dict(event='operator_exit_requested', pc_monotonic_ns=now_ns))
        self.status = 'operator_stop_exit_requested' if self.exit_requested else reason

    def observe(self, sample, now_ns, *, moving=False, stopping=False, stopped=False):
        self.reset_requested = False
        self.sample = sample
        try:
            if not isinstance(sample, dict) or sample.get('valid') is not True:
                raise ValueError('operator input unavailable')
            stamp, received = sample['timestamp_ns'], sample['pc_read_ns']
            if (type(stamp) is not int or stamp <= 0 or type(received) is not int
                    or not 0 <= now_ns-received <= self.timeout_ns):
                raise ValueError('operator input timestamp invalid')
            for key in ('left_click', 'right_click', 'a', 'b', 'y'):
                if type(sample[key]) is not bool:
                    raise ValueError('operator button malformed')
            for key in ('grip', 'trigger'):
                value = sample[key]
                if (isinstance(value, bool) or not isinstance(value, (int, float))
                        or not math.isfinite(value) or not 0 <= value <= 1):
                    raise ValueError('operator analogue control malformed')
            for key in ('left_axis', 'right_axis'):
                values = sample[key]
                if len(values) != 2 or any(isinstance(v, bool) or not isinstance(v, (int, float))
                        or not math.isfinite(v) or not -1 <= v <= 1 for v in values):
                    raise ValueError('operator stick malformed')
            if self.last_stamp is not None and stamp < self.last_stamp:
                self.last_stamp, self.last_progress_ns = stamp, now_ns
                raise ValueError('operator input clock reset')
            fresh = stamp != self.last_stamp
            if fresh:
                gap = self.last_progress_ns is not None and now_ns-self.last_progress_ns > self.timeout_ns
                self.last_stamp, self.last_progress_ns = stamp, now_ns
                if gap:
                    raise ValueError('operator input stream gap')
            elif self.last_progress_ns is None or now_ns-self.last_progress_ns > self.timeout_ns:
                raise ValueError('operator input stalled')
        except (KeyError, TypeError, ValueError, OverflowError):
            if self.armed or moving or stopping or self.latched:
                self._trip('operator_stop_input_unavailable', now_ns)
            self.armed = self.released = self._trigger_released = False
            self.status = 'operator_stop_input_unavailable' if self.latched else 'operator_controls_wait_release'
            return

        self.ever_valid = True
        neutral = all(abs(v) <= self.deadzone for k in ('left_axis', 'right_axis') for v in sample[k])
        grip = sample['grip'] >= self.grip_threshold
        trigger = sample['trigger'] >= self.trigger_on
        released_trigger = sample['trigger'] <= self.trigger_off
        other_released = not any(sample[k] for k in ('a', 'b', 'y', 'left_click', 'right_click'))

        # A stop is accepted even on the first available sample or a held key.
        # It never needs a good pose, an alignment, a Grip release or long press.
        if sample['left_click']:
            self._trip('operator_stop_exit_requested', now_ns, exit_requested=True)
        elif not self.latched and trigger and (grip or moving or stopping):
            self._trip('operator_trigger_stop', now_ns)

        if self.latched:
            if self.exit_requested:
                return
            if not stopped:
                self.released = self._trigger_released = False
                self.status = 'operator_stop_locked'
            elif fresh and not grip and neutral and other_released:
                if released_trigger:
                    self.released = self._trigger_released = True
                    self.status = 'operator_stop_press_trigger_to_reset'
                elif trigger and self.released and self._trigger_released:
                    self.reset_requested = True
                    self._trigger_released = False
                    self.status = 'operator_stop_reset_requested'
            elif fresh:
                self.released = self._trigger_released = False
                self.status = 'operator_stop_release_controls'
            return

        if not self.armed:
            if fresh and not grip and released_trigger and neutral and other_released:
                self.armed = True
            self.status = 'operator_controls_ready' if self.armed else 'operator_controls_wait_release'

    def take_stop_request(self):
        result, self._stop_pending = self._stop_pending, False
        return result

    def request_stop(self, reason, now_ns):
        self._trip(reason, now_ns)

    def complete_reset(self, now_ns):
        if not self.latched or self.exit_requested or not self.reset_requested:
            raise RuntimeError('An explicit operator reset and confirmed stop are required')
        if self.reason == 'operator_trigger_stop':
            self.trigger_stop_verified = True
        self.latched = self.released = self.reset_requested = False
        self.armed = True
        self.reason = None
        self.status = 'operator_stop_reset'
        self._events.append(dict(event='operator_stop_reset', pc_monotonic_ns=now_ns))

    def events(self):
        result, self._events = self._events, []
        return result
