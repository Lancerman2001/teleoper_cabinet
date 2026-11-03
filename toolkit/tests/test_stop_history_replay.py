"""Synthetic replay checks monitor verdicts without publishing device records."""
import json
from pathlib import Path
import unittest

from teleop_toolkit.stop_monitor import StopMonitor


FIXTURE = json.loads((Path(__file__).parent / 'fixtures/synthetic_stop_feedback.json').read_text())


class SyntheticStopReplayTests(unittest.TestCase):
    def replay(self, case):
        monitor = StopMonitor()
        monitor.request(0, case['initial_joint_deg'])
        events = []
        for observation in case['observations']:
            events.extend(monitor.observe(observation['joint_deg'], observation['now_ns'],
                                          sample_timestamp_ns=observation['sample_ns']))
        if monitor.pending:
            last = case['observations'][-1]
            # A deadline must fail even when the caller repeats its last
            # sample; repeated data cannot invent an independent stable read.
            events.extend(monitor.observe(last['joint_deg'], monitor.deadline_ns,
                                          sample_timestamp_ns=last['sample_ns']))
        return monitor, events

    def test_transient_motion_then_fresh_stability_passes(self):
        monitor, events = self.replay(FIXTURE['cases'][0])
        self.assertEqual(events[-1]['event'], 'stop_confirmed')
        self.assertLess(events[-1]['elapsed_ms'], 1000)
        self.assertGreaterEqual(events[-1]['window_duration_ms'], 120)
        self.assertLessEqual(events[-1]['max_joint_range_deg'], .02)
        self.assertIsNone(monitor.failure)

    def test_continued_synthetic_motion_cannot_be_reclassified_as_stable(self):
        monitor, events = self.replay(FIXTURE['cases'][1])
        self.assertFalse(any(e['event'] == 'stop_confirmed' for e in events))
        self.assertEqual(events[-1]['event'], 'stop_unconfirmed')
        self.assertEqual(events[-1]['reason'], 'timeout')
        self.assertGreater(events[-1]['max_joint_drift_deg'], 1.2)
        self.assertTrue(monitor.failure)

    def test_unchanged_stale_data_cannot_confirm_a_stop(self):
        monitor, events = self.replay(FIXTURE['cases'][2])
        self.assertFalse(any(e['event'] == 'stop_confirmed' for e in events))
        self.assertEqual(events[-1]['event'], 'stop_unconfirmed')
        self.assertEqual(events[-1]['reason'], 'timeout')
        self.assertGreater(events[-1]['ignored_observations'], 0)
        self.assertEqual(events[-1]['last_ignored_reason'], 'stale_feedback')
        self.assertTrue(monitor.failure)


if __name__ == '__main__':
    unittest.main()
