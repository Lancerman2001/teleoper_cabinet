"""Local runtime/backend rearming with recorded-like timing; no SDK endpoints.

The real backend validator and runtime recovery helper are exercised against a
guard that fails if a device endpoint is touched. Fake connection state permits
only the SDK-free write-latch validator to run.
"""
from copy import deepcopy
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import numpy as np

from teleop_toolkit.hardware import RealManBackend, RearmEvidenceExpired
from teleop_toolkit.runtime import attempt_arm_rearm
from teleop_toolkit.stop_gate import ArmStopGate
from teleop_toolkit.stop_monitor import StopMonitor


BASE = 1_000_000_000
STEP = 20_000_000


class NoDeviceEndpoints:
    def __getattr__(self, name):
        raise AssertionError(f"Unexpected device endpoint access: {name}")


class Events:
    def __init__(self):
        self.rows = []

    def event(self, row):
        self.rows.append(deepcopy(row))


def frame(stamp, grip=0.):
    return SimpleNamespace(timestamp_ns=stamp, right_grip=grip)


def stopped(*, source='grip', input_timeout_ms=200):
    gate = ArmStopGate(.9, fine_deadzone=.15, input_timeout_ms=input_timeout_ms)
    monitor = StopMonitor(timeout_s=2.)
    requested = monitor.request(BASE, np.zeros(6))
    requested[0]['rearm_source'] = source
    gate.stop_events(requested, arm_attempts=7)
    ack = BASE + 5_000_000
    monitor.acknowledge(ack)
    gate.observe_real_frame(frame(1, 1.), BASE + STEP, valid=True)
    for i in range(1, 8):
        stamp = BASE + i * STEP
        gate.stop_events(monitor.observe(np.zeros(6), stamp,
            sample_timestamp_ns=stamp), arm_attempts=7)
    if gate.confirmation is None:
        raise AssertionError('Fixture did not create a valid stop confirmation')
    device = NoDeviceEndpoints()
    backend = RealManBackend(dict(stop_mode='quick'), motion_enabled=True,
                             stop_confirmation_timeout_s=2., sdk=device)
    backend.arm = device
    backend.connected = True  # Local validation only: never call connect/close.
    backend._arm_stop_latched = True
    backend.last_stop_report = dict(stop_started_ns=BASE+1,
        stop_sdk_returned_ns=ack, stop_sdk_return_code=0)
    return backend, gate


def motion(stamp, read_ns, *, right=(0., 0.), left=(0., 0.), **extra):
    return dict(timestamp_ns=stamp, pc_read_ns=read_ns, valid=True,
                right_axis=list(right), left_axis=list(left), **extra)


class RearmRecoveryTests(unittest.TestCase):
    def test_real_backend_accepts_79_ms_old_release_proof_without_device_call(self):
        backend, gate = stopped()
        sample = gate.confirmation['confirmed_sample_timestamp_ns']
        observed = sample + 79_000_000
        proof = gate.observe_real_frame(frame(2), observed, valid=True,
                                       now_ns=observed)
        self.assertIsNotNone(proof)
        with patch('teleop_toolkit.hardware.time.monotonic_ns', return_value=observed):
            self.assertTrue(attempt_arm_rearm(backend, gate, proof))
        self.assertFalse(gate.blocked or backend._arm_stop_latched)

    def test_81p816675_ms_race_defers_then_new_proof_and_real_release_recovers(self):
        backend, gate = stopped()
        original = deepcopy(gate.initial_confirmation)
        original_report = backend.last_stop_report
        sample = gate.confirmation['confirmed_sample_timestamp_ns']
        observed = sample + 79_000_000
        proof = gate.observe_real_frame(frame(2), observed, valid=True,
                                       now_ns=observed)
        self.assertIsNotNone(proof)
        self.assertFalse(gate.blocked)  # Runtime must restore this after expiry.
        recorder = Events()
        checked = sample + 81_816_675
        with patch('teleop_toolkit.hardware.time.monotonic_ns', return_value=checked):
            self.assertFalse(attempt_arm_rearm(backend, gate, proof, recorder))
        self.assertTrue(gate.blocked and backend._arm_stop_latched)
        self.assertIsNone(gate.confirmation)
        self.assertEqual(gate.initial_confirmation, original)
        self.assertEqual(recorder.rows, [dict(event='arm_rearm_deferred',
            reason='evidence_expired', sample_timestamp_ns=sample,
            checked_at_ns=checked, age_ms=81.816675)])

        # Only read-only feedback is needed to replace the expired proof. It
        # remains linked to the successful original stop and its original ACK.
        logs = []
        for i in range(7):
            stamp = BASE + 400_000_000 + i * STEP
            logs += gate.refresh_feedback(np.zeros(6), stamp,
                                          sample_timestamp_ns=stamp)
        self.assertTrue(any(e['event']=='arm_rearm_stability_confirmed' for e in logs))
        self.assertEqual(gate.confirmation['initial_stop_confirmation'], original)
        fresh = gate.confirmation['confirmed_sample_timestamp_ns'] + STEP
        proof = gate.observe_real_frame(frame(3), fresh, valid=True, now_ns=fresh)
        self.assertIsNotNone(proof)
        with patch('teleop_toolkit.hardware.time.monotonic_ns', return_value=fresh):
            self.assertTrue(attempt_arm_rearm(backend, gate, proof, recorder))
        self.assertFalse(gate.blocked or backend._arm_stop_latched)
        self.assertIs(backend.last_stop_report, original_report)
        self.assertEqual(len(recorder.rows), 1)

    def test_current_time_gate_rejects_age_crossing_before_backend_attempt(self):
        backend, gate = stopped()
        sample = gate.confirmation['confirmed_sample_timestamp_ns']
        proof = gate.observe_real_frame(frame(2), sample+79_000_000, valid=True,
                                       now_ns=sample+81_816_675)
        self.assertIsNone(proof)
        self.assertTrue(gate.blocked and backend._arm_stop_latched)

    def test_malformed_expired_proof_is_fatal_and_never_clears_backend_latch(self):
        backend, gate = stopped()
        sample = gate.confirmation['confirmed_sample_timestamp_ns']
        proof = gate.observe_real_frame(frame(2), sample+STEP, valid=True,
                                       now_ns=sample+STEP)
        proof['max_joint_range_deg'] = .03
        recorder = Events()
        with patch('teleop_toolkit.hardware.time.monotonic_ns',
                   return_value=sample+81_816_675):
            with self.assertRaises(PermissionError) as error:
                attempt_arm_rearm(backend, gate, proof, recorder)
        self.assertNotIsInstance(error.exception, RearmEvidenceExpired)
        self.assertTrue(backend._arm_stop_latched)
        self.assertEqual(recorder.rows, [])


class FineNeutralRearmTests(unittest.TestCase):
    def seeded(self, *, input_timeout_ms=200):
        backend, gate = stopped(source='fine_neutral', input_timeout_ms=input_timeout_ms)
        sample = gate.confirmation['confirmed_sample_timestamp_ns']
        first = sample + 5_000_000
        # A single package cannot establish that the motion input progressed.
        self.assertIsNone(gate.observe_real_frame(frame(2, 1.), first, valid=True,
            now_ns=first, motion_controls=motion(10, first)))
        self.assertTrue(gate.blocked)
        return backend, gate, sample

    def test_two_fresh_raw_neutral_samples_rearm_fine_stop_with_grip_held(self):
        backend, gate, sample = self.seeded()
        stamp = sample + STEP
        proof = gate.observe_real_frame(frame(3, 1.), stamp, valid=True,
            now_ns=stamp, motion_controls=motion(11, stamp,
                right=(.15, -.15), left=(.0, -.15)))
        self.assertIsNotNone(proof)
        with patch('teleop_toolkit.hardware.time.monotonic_ns', return_value=stamp):
            self.assertTrue(attempt_arm_rearm(backend, gate, proof))
        self.assertFalse(gate.blocked or backend._arm_stop_latched)

    def test_dominant_axis_or_filtered_neutral_cannot_replace_raw_centering(self):
        backend, gate, sample = self.seeded()
        stamp = sample + STEP
        raw = motion(11, stamp, right=(.4, 0),
                     selected_axes=[], neutral=True)
        self.assertIsNone(gate.observe_real_frame(frame(3, 1.), stamp,
            valid=True, now_ns=stamp, motion_controls=raw))
        self.assertTrue(gate.blocked and backend._arm_stop_latched)

    def test_motion_duplicate_and_reset_cannot_rearm_even_with_new_xr_frame(self):
        for motion_stamp in (10, 9):
            with self.subTest(motion_stamp=motion_stamp):
                backend, gate, sample = self.seeded()
                stamp = sample + STEP
                self.assertIsNone(gate.observe_real_frame(frame(3, 1.), stamp,
                    valid=True, now_ns=stamp,
                    motion_controls=motion(motion_stamp, stamp)))
                self.assertTrue(gate.blocked and backend._arm_stop_latched)

    def test_xr_duplicate_reset_and_invalid_sample_cannot_rearm(self):
        for source_stamp, valid in ((2, True), (1, True), (3, False)):
            with self.subTest(source_stamp=source_stamp, valid=valid):
                backend, gate, sample = self.seeded()
                stamp = sample + STEP
                self.assertIsNone(gate.observe_real_frame(frame(source_stamp, 1.), stamp,
                    valid=valid, now_ns=stamp, motion_controls=motion(11, stamp)))
                self.assertTrue(gate.blocked and backend._arm_stop_latched)

    def test_invalid_stale_future_or_non_neutral_motion_packages_keep_both_latches(self):
        for kind in ('invalid', 'stale', 'future', 'before_confirmation',
                     'right_active', 'left_active', 'boolean_axis', 'nan_axis',
                     'bad_length', 'missing_axis', 'bad_timestamp'):
            with self.subTest(kind=kind):
                backend, gate, sample = self.seeded()
                stamp = sample + STEP
                packet = motion(11, stamp)
                if kind == 'invalid': packet['valid'] = False
                elif kind == 'stale': packet['pc_read_ns'] = stamp-201_000_000
                elif kind == 'future': packet['pc_read_ns'] = stamp+1
                elif kind == 'before_confirmation': packet['pc_read_ns'] = sample-1
                elif kind == 'right_active': packet['right_axis'][0] = .1500001
                elif kind == 'left_active': packet['left_axis'][1] = -.4
                elif kind == 'boolean_axis': packet['right_axis'][0] = False
                elif kind == 'nan_axis': packet['left_axis'][0] = float('nan')
                elif kind == 'bad_length': packet['right_axis'] = [0]
                elif kind == 'missing_axis': packet.pop('left_axis')
                elif kind == 'bad_timestamp': packet['timestamp_ns'] = True
                self.assertIsNone(gate.observe_real_frame(frame(3, 1.), stamp,
                    valid=True, now_ns=stamp, motion_controls=packet))
                self.assertTrue(gate.blocked and backend._arm_stop_latched)

    def test_motion_age_is_checked_at_current_time_after_feedback_read(self):
        backend, gate, sample = self.seeded(input_timeout_ms=10)
        observed = sample + 10_000_000
        checked = sample + 25_000_000  # Proof fresh; axes package now 15 ms old.
        self.assertIsNone(gate.observe_real_frame(frame(3, 1.), observed,
            valid=True, now_ns=checked, motion_controls=motion(11, observed)))
        self.assertTrue(gate.blocked and backend._arm_stop_latched)

    def test_stale_stop_proof_cannot_be_rearmed_by_fresh_neutral_axes(self):
        backend, gate, sample = self.seeded()
        observed = sample + 81_816_675
        self.assertIsNone(gate.observe_real_frame(frame(3, 1.), observed,
            valid=True, now_ns=observed, motion_controls=motion(11, observed)))
        self.assertTrue(gate.blocked and backend._arm_stop_latched)

    def test_grip_stop_requires_real_grip_release_despite_neutral_sticks(self):
        backend, gate = stopped(source='grip')
        sample = gate.confirmation['confirmed_sample_timestamp_ns']
        for source_stamp, motion_stamp, offset in ((2, 10, 10_000_000),
                                                   (3, 11, 20_000_000)):
            now = sample + offset
            self.assertIsNone(gate.observe_real_frame(frame(source_stamp, 1.), now,
                valid=True, now_ns=now, motion_controls=motion(motion_stamp, now)))
        self.assertTrue(gate.blocked and backend._arm_stop_latched)
        now = sample + 30_000_000
        proof = gate.observe_real_frame(frame(4, 0.), now, valid=True,
            now_ns=now, motion_controls=motion(12, now))
        self.assertIsNotNone(proof)
        with patch('teleop_toolkit.hardware.time.monotonic_ns', return_value=now):
            self.assertTrue(attempt_arm_rearm(backend, gate, proof))
        self.assertFalse(gate.blocked or backend._arm_stop_latched)


if __name__ == '__main__':
    unittest.main()
