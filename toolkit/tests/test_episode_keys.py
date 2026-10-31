"""Recording button admission uses no XR SDK and no robot operations."""
import unittest

from teleop_toolkit.episode_keys import EpisodeKeys


class EpisodeKeyTests(unittest.TestCase):
    def setUp(self):
        self.keys = EpisodeKeys(timeout_ms=100)
        self.now = 1_000_000_000
        self.sequence = 100

    def sample(self, state="IDLE", **buttons):
        self.now += 1_000_000
        self.sequence += 1
        row = dict(timestamp_ns=self.sequence, pc_read_ns=self.now, valid=True,
                   grip=0, trigger=0, x=False, y=False)
        row.update(buttons)
        return self.keys.update(row, state, now_ns=self.now)

    def kinds(self, rows):
        return [row["kind"] for row in rows]

    def test_startup_hold_needs_a_real_release_then_new_edge(self):
        self.assertEqual(self.sample(grip=1), [])
        self.assertEqual(self.sample(grip=1), [])
        self.assertEqual(self.kinds(self.sample()), ["input_ready"])
        self.assertEqual(self.kinds(self.sample(grip=1)), ["start"])
        self.assertEqual(self.sample(grip=1), [])

    def test_stop_priority_prevents_simultaneous_start(self):
        self.sample()
        actions = self.sample(grip=1, trigger=1)
        self.assertNotIn("start", self.kinds(actions))
        self.sample()
        actions = self.sample("STARTING", grip=1, trigger=1, x=1)
        self.assertEqual(self.kinds(actions), ["stop"])

    def test_busy_and_conflicting_edges_are_consumed(self):
        self.sample()
        self.assertEqual(self.sample("SAVING", grip=1)[0]["reason"], "busy")
        self.assertEqual(self.sample("IDLE", grip=1), [])
        self.sample()
        self.assertEqual(self.sample(grip=1, x=1)[0]["reason"], "conflicting_keys")
        self.assertEqual(self.sample(grip=1), [])

    def test_x_only_works_idle_and_y_is_reserved(self):
        self.sample()
        self.assertEqual(self.kinds(self.sample(x=1)), ["cycle_mode"])
        self.sample()
        self.assertEqual(self.sample("RECORDING", x=1)[0]["reason"], "busy")
        self.sample()
        self.assertEqual(self.sample(y=1)[0]["reason"], "y_reserved")

    def test_duplicate_is_not_an_edge_and_timeout_requires_release(self):
        self.sample()
        duplicate = dict(timestamp_ns=self.sequence, pc_read_ns=self.now, valid=True,
                         grip=1, trigger=0, x=0, y=0)
        self.assertEqual(self.keys.update(duplicate, now_ns=self.now), [])
        self.now += 101_000_000
        self.assertEqual(self.keys.update(None, now_ns=self.now)[0]["reason"], "input_timeout")
        self.assertEqual(self.sample(grip=1), [])
        self.sample()
        self.assertEqual(self.kinds(self.sample(grip=1)), ["start"])

    def test_time_reset_and_invalid_input_require_release(self):
        self.sample()
        self.sequence = 1
        self.assertEqual(self.sample(grip=1)[0]["reason"], "timestamp_reset_or_old")
        self.assertEqual(self.sample(grip=1), [])
        self.sample()
        self.assertEqual(self.kinds(self.sample(grip=1)), ["start"])
        self.assertEqual(self.sample(valid=False)[0]["reason"], "invalid_input")
        self.assertEqual(self.sample(grip=1), [])

    def test_trigger_held_in_idle_blocks_later_grip_edge(self):
        self.sample()
        self.sample(trigger=1)
        self.assertEqual(self.sample(trigger=1, grip=1)[0]["reason"], "stop_priority")

    def test_hysteresis_does_not_rearm_partially_released_analog(self):
        self.sample(grip=.4)
        self.assertFalse(self.keys.armed)
        self.sample(grip=.1)
        self.assertTrue(self.keys.armed)
        self.assertEqual(self.kinds(self.sample(grip=.9)), ["start"])
        self.assertEqual(self.sample(grip=.5), [])

    def test_fresh_stop_survives_timeout_but_start_still_needs_release(self):
        self.sample()
        self.now += 101_000_000
        self.keys.update(None, "RECORDING", now_ns=self.now)
        actions = self.sample("RECORDING", grip=1, trigger=1)
        self.assertEqual(self.kinds(actions), ["stop"])
        self.assertTrue(actions[0]["bypassed_start_release_gate"])
        self.assertFalse(self.keys.armed)
        self.assertEqual(self.sample("IDLE", grip=1), [])
        self.sample()
        self.assertEqual(self.kinds(self.sample(grip=1)), ["start"])

    def test_invalid_stale_and_duplicate_stop_are_rejected(self):
        self.sample()
        stale = dict(timestamp_ns=self.sequence + 1, pc_read_ns=self.now - 101_000_000,
                     valid=True, grip=0, trigger=1, x=0, y=0)
        self.assertNotIn("stop", self.kinds(self.keys.update(stale, "RECORDING", now_ns=self.now)))
        self.assertNotIn("stop", self.kinds(self.sample("RECORDING", valid=False, trigger=1)))
        self.sample()
        duplicate = dict(timestamp_ns=self.sequence, pc_read_ns=self.now,
                         valid=True, grip=0, trigger=1, x=0, y=0)
        self.assertEqual(self.keys.update(duplicate, "RECORDING", now_ns=self.now), [])

    def test_external_mode_reset_needs_a_later_real_release(self):
        self.sample()
        self.keys.disarm("new_connection", now_ns=self.now)
        duplicate = dict(timestamp_ns=self.sequence, pc_read_ns=self.now, valid=True,
                         grip=0, trigger=0, x=0, y=0)
        self.assertEqual(self.keys.update(duplicate, now_ns=self.now), [])
        self.assertFalse(self.keys.armed)
        self.assertEqual(self.sample(grip=1, x=1), [])
        self.assertEqual(self.kinds(self.sample()), ["input_ready"])
        self.assertEqual(self.kinds(self.sample(x=1)), ["cycle_mode"])


if __name__ == "__main__":
    unittest.main()
