"""Real recorded feedback must retain its stop verdict after software changes.

This checks the monitor only. It cannot establish the plant's response to a
different stopping command policy, which requires a new physical test.
"""
import json
from pathlib import Path
import unittest

from teleop_toolkit.stop_monitor import StopMonitor


FIXTURE = json.loads((Path(__file__).parent / 'fixtures/stop_feedback_20261031.json').read_text())


class HistoricalStopReplayTests(unittest.TestCase):
    def replay(self, case):
        monitor = StopMonitor()
        monitor.request(0, case['initial_joint_deg'])
        events = []
        for observation in case['observations']:
            events.extend(monitor.observe(observation['joint_deg'], observation['now_ns'],
                                          sample_timestamp_ns=observation['sample_ns']))
        if monitor.pending:
            last = case['observations'][-1]
            # The original runtime did not write the final failed tick. Reuse
            # the last recorded sample at the original deadline, never invent
            # a new independent stable reading.
            events.extend(monitor.observe(last['joint_deg'], monitor.deadline_ns,
                                          sample_timestamp_ns=last['sample_ns']))
        return monitor, events

    def test_recorded_low_speed_stop_still_passes_the_original_criteria(self):
        monitor, events = self.replay(FIXTURE['cases'][0])
        self.assertEqual(events[-1]['event'], 'stop_confirmed')
        self.assertLess(events[-1]['elapsed_ms'], 1000)
        self.assertGreaterEqual(events[-1]['window_duration_ms'], 120)
        self.assertLessEqual(events[-1]['max_joint_range_deg'], .02)
        self.assertIsNone(monitor.failure)

    def test_recorded_high_speed_overshoot_is_not_reclassified_as_success(self):
        monitor, events = self.replay(FIXTURE['cases'][1])
        self.assertFalse(any(e['event'] == 'stop_confirmed' for e in events))
        self.assertEqual(events[-1]['event'], 'stop_unconfirmed')
        self.assertEqual(events[-1]['reason'], 'timeout')
        self.assertGreater(events[-1]['max_joint_drift_deg'], 1.2)
        self.assertTrue(monitor.failure)


if __name__ == '__main__':
    unittest.main()
