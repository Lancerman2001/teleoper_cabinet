"""Local arm rearm gate: stop stability plus a real, fresh Grip release.

The gate never sends SDK commands. Synthetic released frames used by the
control engine cannot authorize rearming; callers feed the original XR sample.
"""
from copy import deepcopy
import math

from .stop_monitor import StopMonitor


class ArmStopGate:
    def __init__(self, grip_threshold):
        self.grip_threshold = float(grip_threshold)
        self.blocked = False
        self.failure = None
        self.requested_ns = None
        self.confirmation = None
        self.initial_confirmation = None
        self.confirmed_arm_attempts = None
        self._last_source_stamp = None
        self._refresh_monitor = None

    def stop_events(self, events, *, arm_attempts):
        for event in events:
            name = event['event']
            if name == 'stop_requested':
                self.blocked = True
                self.failure = None
                self.requested_ns = event['requested_monotonic_ns']
                self.confirmation = None
                self.initial_confirmation = None
                self.confirmed_arm_attempts = None
                self._refresh_monitor = None
            elif (name == 'stop_confirmed'
                  and event['requested_monotonic_ns'] == self.requested_ns
                  and self.failure is None):
                self.confirmation = deepcopy(event)
                self.initial_confirmation = deepcopy(event)
                self.confirmed_arm_attempts = arm_attempts
            elif name == 'stop_unconfirmed':
                self.blocked = True
                self.failure = event.get('error') or event.get('reason') or name
                self.confirmation = None
                self.initial_confirmation = None
                self.confirmed_arm_attempts = None
                self._refresh_monitor = None

    def refresh_feedback(self, joint_deg, now_ns, *, sample_timestamp_ns):
        """Keep a fresh read-only stability proof while waiting for release.

        This secondary check exists only after the original stop passed its
        own deadline. It cannot turn a failed first stop into a pass and sends
        no repeated SDK stop or target. Its log names differ from initial stop
        events so refreshes cannot inflate the initial stop success count.
        """
        if not self.blocked or self.failure is not None or self.initial_confirmation is None:
            return []
        logged = []
        if self._refresh_monitor is None:
            self._refresh_monitor = StopMonitor()
            requested = self._refresh_monitor.request(now_ns, joint_deg)
            logged.extend(dict(event, event='arm_rearm_stability_requested',
                               scope='rearm_stability', original_stop_requested_ns=self.requested_ns)
                          for event in requested)
        events = self._refresh_monitor.observe(joint_deg, now_ns,
                                               sample_timestamp_ns=sample_timestamp_ns)
        for event in events:
            if event['event'] == 'stop_confirmed':
                self.confirmation = dict(event, scope='rearm_stability',
                    initial_stop_confirmation=deepcopy(self.initial_confirmation),
                    original_stop_requested_ns=self.requested_ns)
                logged.append(dict(self.confirmation, event='arm_rearm_stability_confirmed'))
                self._refresh_monitor = None
            elif event['event'] == 'stop_unconfirmed':
                self.failure = event.get('error') or event.get('reason') or 'rearm_stability_failed'
                self.confirmation = None
                self.confirmed_arm_attempts = None
                logged.append(dict(event, event='arm_rearm_stability_unconfirmed',
                    scope='rearm_stability', original_stop_requested_ns=self.requested_ns))
        return logged

    def observe_real_frame(self, frame, observed_ns, *, valid):
        """Return confirmation once, after a later real released XR update.

        ``observed_ns`` is when the original XR read completed, not when a later
        robot feedback read completes. A sample read before the confirmation
        therefore cannot be repurposed as a post-confirmation release.
        """
        stamp = getattr(frame, 'timestamp_ns', None)
        if (type(stamp) is not int or stamp <= 0
                or type(observed_ns) is not int or observed_ns < 0):
            return None
        previous = self._last_source_stamp
        if previous is None or stamp < previous:
            self._last_source_stamp = stamp
            return None
        if stamp == previous:
            return None
        self._last_source_stamp = stamp
        grip = getattr(frame, 'right_grip', None)
        if (not valid or isinstance(grip, bool) or not isinstance(grip, (int, float))
                or not math.isfinite(grip) or not 0 <= grip <= 1):
            return None
        if (not self.blocked or self.failure is not None or self.confirmation is None
                or observed_ns <= self.confirmation['pc_monotonic_ns']
                or observed_ns - self.confirmation['confirmed_sample_timestamp_ns'] > 80_000_000
                or grip >= self.grip_threshold):
            return None
        confirmation = deepcopy(self.confirmation)
        self.blocked = False
        return confirmation

    def confirmed_without_new_arm_attempts(self, arm_attempts, now_ns):
        return (self.failure is None and self.confirmation is not None
                and self.confirmed_arm_attempts == arm_attempts
                and 0 <= now_ns-self.confirmation['confirmed_sample_timestamp_ns'] <= 80_000_000)
