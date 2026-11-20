"""Stage a faster trial behind an observed Grip stop, without changing gain.

The first segment is restricted to a 10 mm / 1 degree intention around its
fresh reference and the previous trial's rates. Only a successful monitored
Grip release after a transmitted target can admit the faster rates. This is
a diagnostic gate, not a certification of physical stopping performance.
"""
from dataclasses import replace
import math

import numpy as np

from .math3d import Pose, angle_between, slerp


class StopValidatedPlanner:
    STARTUP_STOP_MAX_ELAPSED_MS = 1500.

    RATE_CAPS = {
        'max_linear_speed_m_s': .02,
        'max_angular_speed_deg_s': 6.,
        'max_joint_velocity_deg_s': 8.,
        'max_joint_step_deg': .16,
    }

    def __init__(self, planner, *, strict_stop=False):
        if type(strict_stop) is not bool:
            raise ValueError('strict_stop must be a boolean')
        self.planner = planner
        self.strict_stop = strict_stop
        self.failure = None
        self.faster_rates = {key: getattr(planner, key) for key in self.RATE_CAPS}
        for key, maximum in self.RATE_CAPS.items():
            setattr(planner, key, min(getattr(planner, key), maximum))
        self.stage = 'verify_grip_stop'
        self.anchor = None
        self.motion_sent = False
        self.expected_stop_ns = None

    def reset(self, measured, joints):
        self.planner.reset(measured, joints)
        self.anchor = measured.normalized()
        self.motion_sent = False

    def plan(self, requested, measured, joints, dt):
        if self.failure is not None:
            return self.planner._reject('speedup_stop_check_failed')
        limits = []
        if self.stage != 'faster':
            if self.anchor is None:
                self.reset(measured, joints)
            delta = requested.position - self.anchor.position
            distance = float(np.linalg.norm(delta))
            position = requested.position.copy()
            if distance > .01:
                position = self.anchor.position + delta * (.01 / distance)
                limits.append('stop_check_translation')
            quaternion = requested.quaternion.copy()
            angle = angle_between(self.anchor.quaternion, quaternion)
            if angle > np.deg2rad(1.):
                quaternion = slerp(self.anchor.quaternion, quaternion, np.deg2rad(1.) / angle)
                limits.append('stop_check_rotation')
            requested = Pose(position, quaternion)
        result = self.planner.plan(requested, measured, joints, dt)
        if limits:
            result = replace(result, intent_limits=tuple(limits) + tuple(result.intent_limits))
        return result

    def target_sent(self, decision):
        plan = decision.plan
        if (self.stage == 'verify_grip_stop' and plan is not None and plan.accepted
                and self.anchor is not None
                and (np.linalg.norm(plan.pose.position - self.anchor.position) > .0001
                     or angle_between(plan.pose.quaternion, self.anchor.quaternion) > np.deg2rad(.05))):
            self.motion_sent = True

    def grip_stop_requested(self, requested_ns):
        if self.stage == 'verify_grip_stop' and self.motion_sent:
            self.expected_stop_ns = requested_ns

    def stop_events(self, events):
        for event in events:
            if (event['event'] == 'stop_confirmed' and self.expected_stop_ns is not None
                    and event['requested_monotonic_ns'] == self.expected_stop_ns
                    and self.stage == 'verify_grip_stop'):
                self.stage = 'release_before_faster'
                self.expected_stop_ns = None
                if self.strict_stop:
                    elapsed, drift = event.get('elapsed_ms'), event.get('max_joint_drift_deg')
                    valid = all(type(v) in (int, float) and math.isfinite(v) and v >= 0
                                for v in (elapsed, drift))
                    if not valid or elapsed > self.STARTUP_STOP_MAX_ELAPSED_MS or drift > 1.:
                        self.stage = 'failed'
                        self.failure = ('invalid_stop_evidence' if not valid else
                            'stop_too_slow' if elapsed > self.STARTUP_STOP_MAX_ELAPSED_MS else 'stop_drift_too_large')
                        return [{'event': 'speedup_stop_check_failed', 'reason': self.failure,
                            'stop_elapsed_ms': elapsed, 'max_joint_drift_deg': drift,
                            'required_max_elapsed_ms': self.STARTUP_STOP_MAX_ELAPSED_MS,
                            'required_max_joint_drift_deg': 1.}]
                return [{'event': 'speedup_stop_check_passed',
                         'stop_elapsed_ms': event['elapsed_ms'],
                         'next_action': 'release_grip_then_reengage',
                         'faster_rates': dict(self.faster_rates)}]
        return []

    def observe_grip(self, released):
        if self.stage == 'release_before_faster' and released:
            for key, value in self.faster_rates.items():
                setattr(self.planner, key, value)
            self.stage = 'faster'
            return [{'event': 'speedup_rates_enabled', 'rates': dict(self.faster_rates)}]
        return []

    @property
    def must_release_grip(self):
        return self.stage == 'release_before_faster'
