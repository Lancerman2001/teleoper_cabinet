"""Recording button admission uses no XR SDK and no robot operations."""
import unittest

from teleop_toolkit.episode_keys import EpisodeKeys


class EpisodeKeyTests(unittest.TestCase):
    def setUp(self):
        self.keys = EpisodeKeys(timeout_ms=100)
        self.now = 1_000_000_000
        self.sequence = 100

    def sample(self, state="IDLE", *, elapsed_ms=1, **buttons):
        self.now += round(elapsed_ms * 1_000_000)
        self.sequence += 1
        row = dict(timestamp_ns=self.sequence, pc_read_ns=self.now, valid=True,
                   grip=0, trigger=0, x=False, y=False)
        row.update(buttons)
        return self.keys.update(row, state, now_ns=self.now)

    def kinds(self, rows):
        return [row["kind"] for row in rows]

    def hold_to_ready(self):
        actions = []
        for _ in range(51):
            actions.extend(self.sample(elapsed_ms=20, grip=1))
        self.assertTrue(self.keys.start_release_required)
        self.assertNotIn("start", self.kinds(actions))
        return actions

    def confirm_start(self):
        self.hold_to_ready()
        action = self.sample()
        self.assertEqual(self.kinds(action), ["start"])
        self.assertEqual(action[0]["confirmation"], "long_hold_then_release")
        self.assertGreaterEqual(action[0]["hold_duration_ms"], 1000)
        return action

    def test_startup_hold_needs_a_real_release_then_new_edge(self):
        self.assertEqual(self.sample(grip=1), [])
        self.assertEqual(self.sample(grip=1), [])
        self.assertEqual(self.kinds(self.sample()), ["input_ready"])
        self.assertEqual(self.kinds(self.sample(grip=1)), ["start_hold_started"])
        self.assertEqual(self.sample(grip=1), [])
        self.confirm_start()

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
        self.assertEqual(self.kinds(self.sample(grip=1)), ["start_hold_started"])
        self.confirm_start()

    def test_time_reset_and_invalid_input_require_release(self):
        self.sample()
        self.sequence = 1
        self.assertEqual(self.sample(grip=1)[0]["reason"], "timestamp_reset_or_old")
        self.assertEqual(self.sample(grip=1), [])
        self.sample()
        self.assertEqual(self.kinds(self.sample(grip=1)), ["start_hold_started"])
        self.confirm_start()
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
        self.assertEqual(self.kinds(self.sample(grip=.9)), ["start_hold_started"])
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
        self.assertEqual(self.kinds(self.sample(grip=1)), ["start_hold_started"])
        self.confirm_start()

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

    def test_short_press_and_late_release_never_start(self):
        self.sample()
        actions = self.sample(grip=1)
        for _ in range(6):
            actions += self.sample(elapsed_ms=20, grip=1)
        actions += self.sample()
        self.assertNotIn("start", self.kinds(actions))
        self.assertFalse(self.keys.start_pending)
        self.sample(grip=1)
        # No intervening pressed samples: elapsed time alone cannot confirm.
        actions = self.sample(elapsed_ms=1100)
        self.assertNotIn("start", self.kinds(actions))
        self.assertFalse(self.keys.start_pending)

    def test_complete_hold_still_waits_for_all_buttons_released(self):
        self.sample()
        self.sample(grip=1)
        self.hold_to_ready()
        self.assertEqual(self.sample(grip=1), [])
        self.assertTrue(self.keys.start_pending)
        actions = self.sample(x=1)
        self.assertNotIn("start", self.kinds(actions))
        self.assertNotIn("cycle_mode", self.kinds(actions))
        self.assertFalse(self.keys.start_pending)
        self.assertEqual(self.sample(), [])

    def test_duplicate_held_samples_cannot_accumulate_start_confirmation(self):
        self.sample()
        self.sample(grip=1)
        actions = []
        for _ in range(60):
            self.now += 20_000_000
            row = dict(timestamp_ns=self.sequence, pc_read_ns=self.now, valid=True,
                       grip=1, trigger=0, x=0, y=0)
            actions += self.keys.update(row, now_ns=self.now)
        self.assertNotIn("start_hold_ready", self.kinds(actions))
        self.assertNotIn("start", self.kinds(actions))
        self.assertFalse(self.keys.start_pending)
        self.assertFalse(self.keys.armed)

    def test_invalid_input_or_external_reset_cancels_qualified_hold(self):
        for reset in ("invalid", "connection"):
            self.sample()
            self.sample(grip=1)
            self.hold_to_ready()
            if reset == "invalid":
                self.sample(valid=False)
            else:
                self.keys.disarm("new_connection", now_ns=self.now)
            self.assertFalse(self.keys.start_pending)
            self.assertNotIn("start", self.kinds(self.sample()))

    def test_busy_state_consumes_pending_hold_even_without_input(self):
        self.sample()
        self.sample(grip=1)
        self.hold_to_ready()
        self.keys.update(None, "SAVING", now_ns=self.now)
        self.assertFalse(self.keys.start_pending)
        self.assertNotIn("start", self.kinds(self.sample()))

    def test_invalid_hold_policies_are_rejected(self):
        for value in (0, 499, 3001, True, "1000", float("nan")):
            with self.subTest(value=value), self.assertRaises(ValueError):
                EpisodeKeys(start_hold_ms=value)

    def test_synthetic_120ms_left_grip_pulse_never_starts_recording(self):
        keys = EpisodeKeys()
        actions = []
        # Synthetic 50 Hz input: neutral, a 120 ms pulse, then neutral.
        for i in range(48):
            stamp = 1_000_000_000 + i * 20_000_000
            controls = dict(timestamp_ns=stamp, pc_read_ns=stamp, valid=True,
                            grip=1. if 10 <= i < 16 else 0., trigger=0., x=False, y=False)
            actions.extend(keys.update(controls, now_ns=stamp))
        self.assertIn('start_hold_started', self.kinds(actions))
        self.assertNotIn('start_hold_ready', self.kinds(actions))
        self.assertNotIn('start', self.kinds(actions))
        self.assertFalse(keys.start_pending)



if __name__ == "__main__":
    unittest.main()
