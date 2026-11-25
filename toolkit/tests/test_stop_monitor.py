"""Feedback-only stop confirmation; virtual timestamps, no devices or sleeps."""
import unittest

import numpy as np

from teleop_toolkit.stop_monitor import StopMonitor


BASE = 1_000_000_000
STEP = 20_000_000


class StopMonitorTests(unittest.TestCase):
    def test_ack_floor_excludes_pre_ack_feedback_without_resetting_deadline(self):
        monitor = self.monitor()
        deadline = monitor.deadline_ns
        self.assertEqual(monitor.acknowledge(BASE+300_000_000), [])
        self.assertEqual(monitor.deadline_ns, deadline)
        self.assertEqual(monitor.observe(np.zeros(6), BASE+310_000_000,
                         sample_timestamp_ns=BASE+280_000_000), [])
        self.assertEqual(monitor._last_ignored_reason, 'feedback_before_stop_ack')
        for offset in (0,20,40,60,80,100):
            self.assertEqual(monitor.observe(np.zeros(6), BASE+(320+offset)*1_000_000), [])
        event = monitor.observe(np.zeros(6), BASE+440_000_000)[0]
        self.assertEqual(event['event'], 'stop_confirmed')
        self.assertGreaterEqual(event['confirmed_sample_timestamp_ns']-
                                round(event['window_duration_ms']*1e6), BASE+300_000_000)

    def test_late_ack_cannot_restart_the_stop_deadline(self):
        monitor = self.monitor()
        event = monitor.acknowledge(BASE+1_000_000_000)[0]
        self.assertEqual(event['event'], 'stop_unconfirmed')
        self.assertEqual(event['reason'], 'timeout')
        self.assertEqual(monitor.deadline_ns, BASE+1_000_000_000)

    def monitor(self, initial=None, **kwargs):
        monitor = StopMonitor(**kwargs)
        events = monitor.request(BASE, initial)
        self.assertEqual([event['event'] for event in events], ['stop_requested'])
        self.assertTrue(monitor.pending)
        return monitor

    def test_one_identical_sample_and_two_sample_span_cannot_confirm_stop(self):
        monitor = self.monitor()
        self.assertEqual(monitor.observe(np.zeros(6), BASE), [])
        self.assertEqual(monitor.observe(np.zeros(6), BASE + STEP), [])
        self.assertTrue(monitor.pending)
        # Even a long two-sample interval is not a continuous observed window.
        self.assertEqual(monitor.observe(np.zeros(6), BASE + 200_000_000), [])
        self.assertTrue(monitor.pending)

    def test_noisy_stationary_feedback_requires_full_window_and_records_thresholds(self):
        initial = np.array([10, -20, 30, -40, 50, 280.])
        monitor = self.monitor(initial)
        for i in range(6):
            self.assertEqual(monitor.observe(initial + (-1) ** i * .001, BASE + i * STEP), [])
        events = monitor.observe(initial + .001, BASE + 6 * STEP)
        self.assertEqual(len(events), 1)
        event = events[0]
        self.assertEqual(event['event'], 'stop_confirmed')
        self.assertFalse(monitor.pending)
        self.assertIsNone(monitor.failure)
        self.assertEqual(event['elapsed_ms'], 120)
        self.assertEqual(event['window_duration_ms'], 120)
        self.assertEqual(event['window_sample_count'], 7)
        self.assertLessEqual(event['max_joint_range_deg'], .02)
        self.assertAlmostEqual(event['max_joint_drift_deg'], .001)
        self.assertEqual(event['stable_window_min_ms'], 120)
        self.assertEqual(event['min_independent_samples'], 3)
        self.assertEqual(event['stable_range_limit_deg'], .02)

    def test_three_distinct_readings_covering_the_full_window_can_confirm(self):
        monitor = self.monitor()
        self.assertEqual(monitor.observe(np.zeros(6), BASE), [])
        self.assertEqual(monitor.observe(np.zeros(6), BASE + 60_000_000), [])
        event = monitor.observe(np.zeros(6), BASE + 120_000_000)[0]
        self.assertEqual(event['event'], 'stop_confirmed')
        self.assertEqual(event['window_sample_count'], 3)
        self.assertEqual(event['window_duration_ms'], 120)

    def test_continuous_motion_above_tolerance_times_out_instead_of_false_stable(self):
        monitor = self.monitor(np.zeros(6))
        for i in range(50):
            joints = np.array([i * .005, 0, 0, 0, 0, 0])
            self.assertEqual(monitor.observe(joints, BASE + i * STEP), [])
        event = monitor.observe([.25, 0, 0, 0, 0, 0], BASE + 50 * STEP)[0]
        self.assertEqual(event['event'], 'stop_unconfirmed')
        self.assertEqual(event['reason'], 'timeout')
        self.assertEqual(event['elapsed_ms'], 1000)
        self.assertAlmostEqual(event['max_joint_drift_deg'], .25)
        self.assertFalse(monitor.pending)
        self.assertTrue(monitor.failure)
        with self.assertRaisesRegex(RuntimeError, 'previously failed'):
            monitor.request(BASE + 51 * STEP)

    def test_two_second_deadline_allows_motion_to_settle_after_one_second(self):
        monitor = self.monitor(np.zeros(6), timeout_s=2)
        self.assertEqual(monitor.deadline_ns, BASE + 2_000_000_000)
        result = None
        # Joint 1 keeps moving through 1.18 s; it then settles and must still
        # provide a complete 120 ms stable feedback window before the deadline.
        for i in range(67):
            q = np.zeros(6)
            q[0] = min(i, 59) * .01 if i < 60 else .59
            events = monitor.observe(q, BASE + i * STEP)
            if events:
                result = events[0]
                break
        self.assertIsNotNone(result)
        self.assertEqual(result['event'], 'stop_confirmed')
        self.assertGreater(result['elapsed_ms'], 1000)
        self.assertLess(result['elapsed_ms'], 2000)
        self.assertEqual(result['confirmation_timeout_ms'], 2000)

    def test_two_point_five_second_deadline_allows_settling_after_two_seconds(self):
        monitor = self.monitor(np.zeros(6), timeout_s=2.5)
        result = None
        for i in range(125):
            joints = np.zeros(6)
            joints[0] = min(i, 109) * .011
            events = monitor.observe(joints, BASE + i * STEP)
            if events:
                result = events[0]
                break
        self.assertIsNotNone(result)
        self.assertEqual(result['event'], 'stop_confirmed')
        self.assertGreater(result['elapsed_ms'], 2000)
        self.assertLess(result['elapsed_ms'], 2500)
        self.assertEqual(result['confirmation_timeout_ms'], 2500)
        self.assertGreaterEqual(result['window_duration_ms'], 120)
        self.assertLessEqual(result['max_joint_range_deg'], .02)

    def test_continuous_motion_still_times_out_at_two_point_five_seconds(self):
        monitor = self.monitor(np.zeros(6), timeout_s=2.5)
        for i in range(125):
            joints = np.zeros(6)
            joints[0] = i * .01
            self.assertEqual(monitor.observe(joints, BASE + i * STEP), [])
        event = monitor.observe([1.25, 0, 0, 0, 0, 0], BASE + 125 * STEP)[0]
        self.assertEqual(event['event'], 'stop_unconfirmed')
        self.assertEqual(event['reason'], 'timeout')
        self.assertEqual(event['elapsed_ms'], 2500)

    def test_motion_then_settling_confirms_only_after_a_stable_feedback_window(self):
        monitor = self.monitor(np.zeros(6))
        result = None
        for i in range(30):
            q = np.zeros(6)
            q[0] = min(i, 10) * .01 + (.001 if i % 2 else -.001)
            events = monitor.observe(q, BASE + i * STEP)
            if events:
                result = events[0]
                break
        self.assertIsNotNone(result)
        self.assertEqual(result['event'], 'stop_confirmed')
        self.assertGreaterEqual(result['elapsed_ms'], 300)
        self.assertAlmostEqual(result['max_joint_drift_deg'], .101)

    def test_repeated_request_keeps_original_deadline_and_initial_joints(self):
        original = np.arange(6, dtype=float)
        monitor = self.monitor(original)
        self.assertEqual(monitor.request(BASE + 900_000_000, original + 10), [])
        self.assertEqual(monitor.requested_ns, BASE)
        self.assertEqual(monitor.deadline_ns, BASE + 1_000_000_000)
        np.testing.assert_array_equal(monitor.initial_joint_deg, original)
        event = monitor.request(BASE + 1_000_000_000, original + 20)[0]
        self.assertEqual(event['event'], 'stop_unconfirmed')
        self.assertEqual(event['elapsed_ms'], 1000)

    def test_initial_joints_are_copied_and_first_observation_can_supply_origin(self):
        original = np.zeros(6)
        monitor = self.monitor(original)
        original[:] = 10
        np.testing.assert_array_equal(monitor.initial_joint_deg, np.zeros(6))
        monitor = self.monitor()
        self.assertEqual(monitor.observe([1, 2, 3, 4, 5, 280], BASE), [])
        np.testing.assert_array_equal(monitor.initial_joint_deg, [1, 2, 3, 4, 5, 280])

    def test_duplicate_feedback_timestamps_cannot_create_independent_observations(self):
        monitor = self.monitor()
        for i in range(50):
            self.assertEqual(monitor.observe(np.zeros(6), BASE + i * STEP,
                                            sample_timestamp_ns=BASE), [])
        event = monitor.observe(np.zeros(6), BASE + 1_000_000_000,
                                sample_timestamp_ns=BASE)[0]
        self.assertEqual(event['event'], 'stop_unconfirmed')
        self.assertEqual(event['observation_count'], 1)
        self.assertEqual(event['ignored_observations'], 50)

    def test_feedback_older_than_stop_request_never_confirms_stop(self):
        monitor = self.monitor()
        self.assertEqual(monitor.observe(np.zeros(6), BASE,
                                        sample_timestamp_ns=BASE - 1), [])
        self.assertTrue(monitor.pending)
        self.assertEqual(monitor._observations, 0)

    def test_delayed_and_sparse_samples_do_not_fake_a_stability_window(self):
        for delay in (True, False):
            with self.subTest(delayed=delay):
                monitor = self.monitor()
                for i in range(1, 5):
                    now = BASE + i * 200_000_000
                    timestamp = now - 150_000_000 if delay else now
                    self.assertEqual(monitor.observe(np.zeros(6), now,
                                                    sample_timestamp_ns=timestamp), [])
                event = monitor.observe(np.zeros(6), BASE + 1_000_000_000)[0]
                self.assertEqual(event['event'], 'stop_unconfirmed')

    def test_every_joint_must_settle_not_only_first_or_average_joint(self):
        monitor = self.monitor()
        for i in range(50):
            q = np.zeros(6)
            q[5] = i * .005
            self.assertEqual(monitor.observe(q, BASE + i * STEP), [])
        self.assertEqual(monitor.observe([0, 0, 0, 0, 0, .25], BASE + 1_000_000_000)[0]['event'],
                         'stop_unconfirmed')

    def test_invalid_feedback_and_future_or_backward_times_fail_explicitly(self):
        cases = [(np.zeros(5), BASE, None), ([0, 0, 0, 0, 0, np.nan], BASE, None),
                 ([0, 0, 0, 0, 0, np.inf], BASE, None), ([True] * 6, BASE, None),
                 ([True, 0, 0, 0, 0, 0], BASE, None),
                 (np.zeros(6), BASE, BASE + 1), (np.zeros(6), BASE - 1, None),
                 (np.zeros(6), float('nan'), None)]
        for joints, now, sample in cases:
            with self.subTest(joints=joints, now=now, sample=sample):
                monitor = self.monitor()
                events = monitor.observe(joints, now, sample_timestamp_ns=sample)
                self.assertEqual(events[0]['event'], 'stop_unconfirmed')
                self.assertFalse(monitor.pending)
                self.assertTrue(monitor.failure)

    def test_next_stop_after_success_starts_a_new_window(self):
        monitor = self.monitor()
        for i in range(7):
            monitor.observe(np.zeros(6), BASE + i * STEP)
        self.assertFalse(monitor.pending)
        self.assertEqual(monitor.observe(np.zeros(6), BASE + 7 * STEP), [])
        events = monitor.request(BASE + 8 * STEP, np.ones(6))
        self.assertEqual(events[0]['event'], 'stop_requested')
        self.assertTrue(monitor.pending)
        self.assertEqual(monitor.observe(np.ones(6), BASE + 8 * STEP), [])

    def test_weaker_or_impossible_confirmation_configuration_is_rejected(self):
        for kwargs in ({'stable_window_s': .1}, {'stable_range_deg': .03},
                       {'min_samples': 2}, {'timeout_s': .12}, {'timeout_s': 2.500001},
                       {'max_sample_gap_s': float('inf')}):
            with self.subTest(kwargs=kwargs):
                with self.assertRaises(ValueError):
                    StopMonitor(**kwargs)


if __name__ == '__main__':
    unittest.main()
