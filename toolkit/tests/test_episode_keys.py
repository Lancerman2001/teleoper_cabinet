"""Recording toggle admission uses synthetic controls and no device SDK."""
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

    def test_startup_held_trigger_needs_release_before_a_new_start_edge(self):
        self.assertEqual(self.sample(trigger=1), [])
        self.assertEqual(self.sample(trigger=1), [])
        self.assertEqual(self.kinds(self.sample()), ["input_ready"])
        action, = self.sample(trigger=1)
        self.assertEqual(action["kind"], "start")
        self.assertEqual(action["confirmation"], "left_trigger_press")

    def test_one_press_starts_second_press_stops_and_third_starts_next_episode(self):
        self.sample()
        self.assertEqual(self.kinds(self.sample(trigger=1)), ["start"])
        self.assertEqual(self.sample("STARTING", trigger=1), [])
        self.assertEqual(self.sample("RECORDING", trigger=1), [])
        self.sample("RECORDING")
        self.assertEqual(self.kinds(self.sample("RECORDING", trigger=1)), ["stop"])
        self.assertEqual(self.sample("SAVING", trigger=1), [])
        self.assertEqual(self.sample("IDLE", trigger=1), [])
        self.sample()
        self.assertEqual(self.kinds(self.sample(trigger=1)), ["start"])

    def test_held_trigger_across_camera_startup_never_becomes_a_stop(self):
        self.sample()
        self.sample(trigger=1)
        actions = []
        for i in range(120):
            actions += self.sample("STARTING" if i < 60 else "RECORDING", trigger=1, elapsed_ms=20)
        self.assertEqual(actions, [])

    def test_new_press_can_cancel_camera_startup(self):
        self.sample()
        self.sample(trigger=1)
        self.sample("STARTING")
        self.assertEqual(self.kinds(self.sample("STARTING", trigger=1)), ["stop"])

    def test_short_and_long_left_grip_presses_never_start_or_stop(self):
        self.sample()
        for state in ("IDLE", "STARTING", "RECORDING"):
            self.sample(state)
            actions = []
            for _ in range(80):
                actions += self.sample(state, grip=1, elapsed_ms=20)
            actions += self.sample(state)
            self.assertNotIn("start", self.kinds(actions))
            self.assertNotIn("stop", self.kinds(actions))

    def test_stop_wins_over_other_buttons_but_conflicting_start_is_ignored(self):
        self.sample()
        action, = self.sample(trigger=1, x=1)
        self.assertEqual(action["reason"], "conflicting_keys")
        self.assertNotIn("start", self.kinds([action]))
        self.sample()
        self.assertEqual(self.kinds(self.sample("RECORDING", grip=1, trigger=1, x=1, y=1)), ["stop"])

    def test_busy_presses_are_consumed_and_never_start_after_save(self):
        self.sample()
        self.assertEqual(self.sample("SAVING", trigger=1)[0]["reason"], "busy")
        self.assertEqual(self.sample("IDLE", trigger=1), [])
        self.sample()
        self.assertEqual(self.kinds(self.sample(trigger=1)), ["start"])

    def test_x_only_works_idle_and_y_remains_reserved(self):
        self.sample()
        self.assertEqual(self.kinds(self.sample(x=1)), ["cycle_mode"])
        self.sample()
        self.assertEqual(self.sample("RECORDING", x=1)[0]["reason"], "busy")
        self.sample()
        self.assertEqual(self.sample(y=1)[0]["reason"], "y_reserved")

    def test_duplicate_input_cannot_start_recording(self):
        self.sample()
        duplicate = dict(timestamp_ns=self.sequence, pc_read_ns=self.now, valid=True,
                         grip=0, trigger=1, x=0, y=0)
        self.assertEqual(self.keys.update(duplicate, now_ns=self.now), [])

    def test_timeout_requires_real_release_before_start(self):
        self.sample()
        self.now += 101_000_000
        self.assertEqual(self.keys.update(None, now_ns=self.now)[0]["reason"], "input_timeout")
        self.assertEqual(self.sample(trigger=1), [])
        self.assertEqual(self.sample(trigger=1), [])
        self.sample()
        self.assertEqual(self.kinds(self.sample(trigger=1)), ["start"])

    def test_time_reset_and_invalid_input_require_release(self):
        self.sample()
        self.sequence = 1
        self.assertEqual(self.sample(trigger=1)[0]["reason"], "timestamp_reset_or_old")
        self.assertEqual(self.sample(trigger=1), [])
        self.sample()
        self.assertEqual(self.kinds(self.sample(trigger=1)), ["start"])
        self.assertEqual(self.sample(valid=False)[0]["reason"], "invalid_input")
        self.assertEqual(self.sample(trigger=1), [])

    def test_analog_hysteresis_requires_full_release_between_clicks(self):
        self.sample(trigger=.4)
        self.assertFalse(self.keys.armed)
        self.sample(trigger=.1)
        self.assertTrue(self.keys.armed)
        self.assertEqual(self.kinds(self.sample(trigger=.9)), ["start"])
        for value in (.5, .3, .54, .9):
            self.assertEqual(self.sample("RECORDING", trigger=value), [])
        self.sample("RECORDING", trigger=.1)
        self.assertEqual(self.kinds(self.sample("RECORDING", trigger=.8)), ["stop"])

    def test_fresh_stop_survives_timeout_and_start_still_needs_release(self):
        self.sample()
        self.now += 101_000_000
        self.keys.update(None, "RECORDING", now_ns=self.now)
        actions = self.sample("RECORDING", grip=1, trigger=1)
        self.assertEqual(self.kinds(actions), ["stop"])
        self.assertTrue(actions[0]["bypassed_start_release_gate"])
        self.assertFalse(self.keys.armed)
        self.assertEqual(self.sample("IDLE", trigger=1), [])
        self.sample()
        self.assertEqual(self.kinds(self.sample(trigger=1)), ["start"])

    def test_timeout_cannot_convert_held_start_press_to_stop(self):
        self.sample()
        self.sample(trigger=1)
        self.now += 101_000_000
        self.keys.update(None, "RECORDING", now_ns=self.now)
        self.assertNotIn("stop", self.kinds(self.sample("RECORDING", trigger=1)))
        self.sample("RECORDING")
        self.assertEqual(self.kinds(self.sample("RECORDING", trigger=1)), ["stop"])

    def test_stale_invalid_duplicate_and_old_stop_samples_are_rejected(self):
        self.sample()
        stale = dict(timestamp_ns=self.sequence + 1, pc_read_ns=self.now - 101_000_000,
                     valid=True, grip=0, trigger=1, x=0, y=0)
        self.assertNotIn("stop", self.kinds(self.keys.update(stale, "RECORDING", now_ns=self.now)))
        self.assertNotIn("stop", self.kinds(self.sample("RECORDING", valid=False, trigger=1)))
        self.sample()
        duplicate = dict(timestamp_ns=self.sequence, pc_read_ns=self.now,
                         valid=True, grip=0, trigger=1, x=0, y=0)
        self.assertEqual(self.keys.update(duplicate, "RECORDING", now_ns=self.now), [])
        self.sequence -= 5
        self.assertNotIn("stop", self.kinds(self.sample("RECORDING", trigger=1)))

    def test_external_connection_reset_requires_new_release_and_press(self):
        self.sample()
        self.keys.disarm("new_connection", now_ns=self.now)
        duplicate = dict(timestamp_ns=self.sequence, pc_read_ns=self.now, valid=True,
                         grip=0, trigger=0, x=0, y=0)
        self.assertEqual(self.keys.update(duplicate, now_ns=self.now), [])
        self.assertFalse(self.keys.armed)
        self.assertEqual(self.sample(trigger=1), [])
        self.assertEqual(self.kinds(self.sample()), ["input_ready"])
        self.assertEqual(self.kinds(self.sample(trigger=1)), ["start"])


if __name__ == "__main__":
    unittest.main()
