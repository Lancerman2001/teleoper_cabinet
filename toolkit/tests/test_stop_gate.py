"""Fresh real-input rearming, with virtual timestamps and no SDK."""
from types import SimpleNamespace
import unittest

import numpy as np

from teleop_toolkit.stop_gate import ArmStopGate
from teleop_toolkit.stop_monitor import StopMonitor


BASE = 1_000_000_000
STEP = 20_000_000


class ArmStopGateTests(unittest.TestCase):
    def frame(self, stamp, grip=0.):
        return SimpleNamespace(timestamp_ns=stamp, right_grip=grip)

    def stopped(self):
        gate = ArmStopGate(.9)
        monitor = StopMonitor()
        gate.stop_events(monitor.request(BASE, np.zeros(6)), arm_attempts=3)
        monitor.acknowledge(BASE+5_000_000)
        gate.observe_real_frame(self.frame(1, 1.), BASE+STEP, valid=True)
        for i in range(1, 8):
            events = monitor.observe(np.zeros(6), BASE+i*STEP,
                                     sample_timestamp_ns=BASE+i*STEP)
            gate.stop_events(events, arm_attempts=3)
        self.assertIsNotNone(gate.confirmation)
        return gate

    def test_requires_later_real_fresh_release_and_emits_one_rearm(self):
        gate = self.stopped()
        self.assertIsNone(gate.observe_real_frame(self.frame(2), BASE+7*STEP, valid=True))
        self.assertIsNone(gate.observe_real_frame(self.frame(3, 1.), BASE+8*STEP, valid=True))
        event = gate.observe_real_frame(self.frame(4), BASE+9*STEP, valid=True)
        self.assertEqual(event['event'], 'stop_confirmed')
        self.assertFalse(gate.blocked)
        self.assertIsNone(gate.observe_real_frame(self.frame(5), BASE+10*STEP, valid=True))

    def test_duplicate_reset_or_invalid_input_does_not_authorize_release(self):
        gate = self.stopped()
        self.assertIsNone(gate.observe_real_frame(self.frame(1), BASE+8*STEP, valid=True))
        self.assertIsNone(gate.observe_real_frame(self.frame(0), BASE+8*STEP, valid=True))
        self.assertIsNone(gate.observe_real_frame(self.frame(2), BASE+8*STEP, valid=False))
        self.assertIsNone(gate.observe_real_frame(self.frame(2), BASE+9*STEP, valid=True))
        self.assertTrue(gate.blocked)

    def test_old_confirmation_waits_for_new_read_only_stability_proof(self):
        gate = self.stopped()
        initial = gate.initial_confirmation.copy()
        self.assertIsNone(gate.observe_real_frame(self.frame(2), BASE+400_000_000, valid=True))
        logs = []
        for i in range(20, 27):
            logs += gate.refresh_feedback(np.zeros(6), BASE+i*STEP,
                                          sample_timestamp_ns=BASE+i*STEP)
        proof = gate.observe_real_frame(self.frame(3), BASE+27*STEP, valid=True)
        self.assertIsNotNone(proof)
        self.assertEqual(proof['scope'], 'rearm_stability')
        self.assertEqual(proof['initial_stop_confirmation'], initial)
        self.assertEqual(proof['original_stop_requested_ns'], BASE)
        self.assertTrue(any(e['event']=='arm_rearm_stability_confirmed' for e in logs))
        self.assertFalse(any(e['event']=='stop_confirmed' for e in logs))

    def test_failed_first_stop_can_never_enter_refresh_or_rearm(self):
        gate = ArmStopGate(.9)
        monitor = StopMonitor()
        gate.stop_events(monitor.request(BASE), arm_attempts=1)
        for i in range(51):
            gate.stop_events(monitor.observe([i*.01,0,0,0,0,0], BASE+i*STEP), arm_attempts=1)
        self.assertTrue(gate.failure)
        self.assertEqual(gate.refresh_feedback(np.zeros(6), BASE+52*STEP,
                         sample_timestamp_ns=BASE+52*STEP), [])
        gate.observe_real_frame(self.frame(1), BASE+52*STEP, valid=True)
        self.assertIsNone(gate.observe_real_frame(self.frame(2), BASE+53*STEP, valid=True))
        self.assertTrue(gate.blocked)

    def test_lost_stability_after_success_remains_locked(self):
        gate = self.stopped()
        logs = []
        for i in range(10, 61):
            logs += gate.refresh_feedback([i*.01,0,0,0,0,0], BASE+i*STEP,
                                          sample_timestamp_ns=BASE+i*STEP)
        self.assertTrue(gate.failure)
        self.assertTrue(any(e['event']=='arm_rearm_stability_unconfirmed' for e in logs))
        self.assertFalse(gate.confirmed_without_new_arm_attempts(3, BASE+60*STEP))

    def test_new_arm_attempt_invalidates_cleanup_skip(self):
        gate = self.stopped()
        self.assertTrue(gate.confirmed_without_new_arm_attempts(3, BASE+8*STEP))
        self.assertFalse(gate.confirmed_without_new_arm_attempts(4, BASE+8*STEP))
        self.assertFalse(gate.confirmed_without_new_arm_attempts(3, BASE+12*STEP))


if __name__ == '__main__':
    unittest.main()
