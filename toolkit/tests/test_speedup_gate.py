"""A faster request cannot take effect before a transmitted, monitored stop."""
from types import SimpleNamespace
import unittest

import numpy as np

from teleop_toolkit.math3d import Pose, angle_between, euler_to_quat, quat_to_euler
from teleop_toolkit.planner import ReachabilityPlanner
from teleop_toolkit.runtime import execute_stop
from teleop_toolkit.speedup import StopValidatedPlanner


def pose(position=(.3, .1, .5), angle=0):
    return Pose(np.asarray(position, dtype=float), euler_to_quat([0, 0, np.deg2rad(angle)]))


def inverse(target, seed):
    return np.r_[(target.position - [.3, .1, .5]) * 100,
                 np.rad2deg(quat_to_euler(target.quaternion))]


class SpeedupGateTests(unittest.TestCase):
    def gate(self):
        p = ReachabilityPlanner(inverse, [-178] * 6, [178] * 6,
            dict(intent_policy='bounded', max_linear_speed_m_s=.04,
                 max_angular_speed_deg_s=12, max_joint_velocity_deg_s=16,
                 max_joint_step_deg=.32, max_joint_tracking_error_deg=5,
                 max_position_lead_m=.05, max_orientation_lead_deg=20,
                 control_rate_hz=50))
        gate = StopValidatedPlanner(p)
        gate.reset(pose(), np.zeros(6))
        return gate

    def moving(self, gate):
        result = gate.plan(pose((.5, .1, .5), 20), pose(), np.zeros(6), .02)
        gate.target_sent(SimpleNamespace(plan=result))
        return result

    def confirmed(self, requested=123):
        return [{'event': 'stop_confirmed', 'requested_monotonic_ns': requested,
                 'elapsed_ms': 160}]

    def test_first_segment_limits_both_motion_types_and_their_rates(self):
        gate = self.gate(); result = self.moving(gate)
        self.assertTrue(result.accepted)
        self.assertLessEqual(np.linalg.norm(result.pose.position - pose().position), .0004 + 1e-12)
        self.assertLessEqual(np.rad2deg(angle_between(result.pose.quaternion, pose().quaternion)), .12 + 1e-9)
        self.assertLessEqual(np.linalg.norm(result.bounded_requested_pose.position - pose().position), .01 + 1e-12)
        self.assertLessEqual(np.rad2deg(angle_between(result.bounded_requested_pose.quaternion, pose().quaternion)), 1 + 1e-8)
        self.assertIn('stop_check_translation', result.intent_limits)
        self.assertIn('stop_check_rotation', result.intent_limits)
        self.assertEqual(gate.planner.max_joint_velocity_deg_s, 8)
        self.assertEqual(gate.planner.max_joint_step_deg, .16)

    def test_idle_release_and_unrelated_stop_cannot_enable_faster_rates(self):
        gate = self.gate(); gate.grip_stop_requested(123)
        self.assertEqual(gate.stop_events(self.confirmed()), [])
        self.moving(gate); gate.grip_stop_requested(123)
        self.assertEqual(gate.stop_events(self.confirmed(999)), [])
        self.assertEqual(gate.observe_grip(True), [])
        self.assertEqual(gate.stage, 'verify_grip_stop')

    def test_confirmation_waits_for_released_grip_before_enabling_both_rates(self):
        gate = self.gate(); self.moving(gate); gate.grip_stop_requested(123)
        self.assertEqual(gate.stop_events(self.confirmed())[0]['event'], 'speedup_stop_check_passed')
        self.assertTrue(gate.must_release_grip)
        self.assertEqual(gate.observe_grip(False), [])
        self.assertEqual(gate.planner.max_angular_speed_deg_s, 6)
        self.assertEqual(gate.observe_grip(True)[0]['event'], 'speedup_rates_enabled')
        self.assertFalse(gate.must_release_grip)
        self.assertEqual(gate.planner.max_linear_speed_m_s, .04)
        self.assertEqual(gate.planner.max_angular_speed_deg_s, 12)
        self.assertEqual(gate.planner.max_joint_velocity_deg_s, 16)
        self.assertEqual(gate.planner.max_joint_tracking_error_deg, 5)

    def test_faster_segment_uses_fresh_reference_and_does_not_keep_initial_spatial_cap(self):
        gate = self.gate(); self.moving(gate); gate.grip_stop_requested(123)
        gate.stop_events(self.confirmed()); gate.observe_grip(True)
        gate.reset(pose(), np.zeros(6))
        result = gate.plan(pose((.5, .1, .5), 20), pose(), np.zeros(6), .02)
        self.assertTrue(result.accepted)
        self.assertAlmostEqual(np.linalg.norm(result.pose.position - pose().position), .0008)
        self.assertAlmostEqual(np.rad2deg(angle_between(result.pose.quaternion, pose().quaternion)), .24, places=6)
        self.assertNotIn('stop_check_translation', result.intent_limits)
        self.assertNotIn('stop_check_rotation', result.intent_limits)

    def test_reference_reset_during_stop_wait_does_not_forget_expected_stop(self):
        gate = self.gate(); self.moving(gate); gate.grip_stop_requested(123)
        gate.reset(pose((.31, .1, .5)), np.ones(6))
        self.assertTrue(gate.stop_events(self.confirmed()))

    def test_unconfirmed_stop_does_not_grant_speedup(self):
        gate = self.gate(); self.moving(gate); gate.grip_stop_requested(123)
        self.assertEqual(gate.stop_events([{'event': 'stop_unconfirmed', 'requested_monotonic_ns': 123}]), [])
        gate.observe_grip(True)
        self.assertEqual(gate.stage, 'verify_grip_stop')


class StopReportTests(unittest.TestCase):
    def test_successful_stop_distinguishes_hold_target_from_user_motion(self):
        counts = {'arm_tx': 7, 'stop_tx': 0}
        result = execute_stop(lambda: {'stop_sdk_returned_ns': 123,
            'hold_attempted': True, 'hold_succeeded': True}, counts)
        self.assertEqual(counts, {'arm_tx': 7, 'stop_tx': 1, 'stop_attempts': 1,
                                 'stop_hold_attempts': 1, 'stop_hold_tx': 1})
        self.assertEqual(result['stop_sdk_returned_ns'], 123)

    def test_hold_failure_retains_ack_and_attempt_but_is_still_raised(self):
        exc = RuntimeError('hold failed')
        exc.stop_report = dict(stop_sdk_returned_ns=123, hold_attempted=True, hold_succeeded=False)
        def stop():
            raise exc
        counts = {'stop_tx': 0}
        with self.assertRaisesRegex(RuntimeError, 'hold failed'):
            execute_stop(stop, counts)
        self.assertEqual(counts['stop_tx'], 1)
        self.assertEqual(counts['stop_hold_attempts'], 1)
        self.assertNotIn('stop_hold_tx', counts)

    def test_failed_quick_stop_is_not_counted_as_ack(self):
        exc = RuntimeError('quick stop failed')
        exc.stop_report = dict(stop_sdk_returned_ns=None, hold_attempted=False, hold_succeeded=False)
        def stop():
            raise exc
        counts = {'stop_tx': 0}
        with self.assertRaises(RuntimeError):
            execute_stop(stop, counts)
        self.assertEqual(counts['stop_tx'], 0)
        self.assertNotIn('stop_hold_attempts', counts)
