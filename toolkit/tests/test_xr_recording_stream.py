"""Timestamp-only lifecycle tests; no XR SDK or device initialization."""
import unittest
from unittest.mock import patch

from teleop_toolkit.xr_recording_stream import XRRecordingStream


class XRRecordingStreamTests(unittest.TestCase):
    def setUp(self):
        self.stream = XRRecordingStream(timeout_ms=1000)
        self.now = 1_000_000_000

    def sample(self, stamp, *, advance_ms=10, **fields):
        self.now += int(advance_ms * 1_000_000)
        controls = dict(stream_timestamp_ns=stamp, stream_pc_read_ns=self.now,
                        timestamp_ns=stamp, pc_read_ns=self.now, valid=True)
        controls.update(fields)
        return self.stream.update(controls, now_ns=self.now)

    def connect(self, stamp=1000):
        self.assertEqual(self.sample(stamp), [])
        event = self.sample(stamp + 1)[0]
        self.assertEqual(event["kind"], "connected")
        return event

    def test_baseline_requires_real_progress_before_first_connection(self):
        self.assertFalse(self.stream.online)
        self.assertEqual(self.stream.generation, 0)
        self.assertIsNone(self.stream.last_progress_ns)
        self.assertEqual(self.sample(10), [])
        self.assertEqual(self.sample(10), [])
        self.assertFalse(self.stream.online)
        event = self.sample(11)[0]
        self.assertEqual(event, dict(kind="connected", reason="stream_started", generation=1,
                                     timestamp_ns=self.now, source_timestamp_ns=11))
        self.assertTrue(self.stream.online)
        self.assertEqual(self.stream.last_progress_ns, self.now)
        self.assertEqual(self.sample(12), [])
        self.assertEqual(self.stream.generation, 1)

    def test_raw_timestamp_progress_ignores_invalid_buttons(self):
        self.assertEqual(self.sample(10, valid=False, grip=float("nan"), error="bad button"), [])
        events = self.sample(11, valid=False, trigger=None, timestamp_ns=0)
        self.assertEqual(events[0]["kind"], "connected")
        self.assertTrue(self.stream.online)
        self.assertEqual(self.sample(12, valid=False, x="broken", y=[]), [])
        self.assertEqual(self.stream.last_progress_ns, self.now)

    def test_raw_fields_take_precedence_over_validated_button_fields(self):
        self.assertEqual(self.sample(10, timestamp_ns=5000, pc_read_ns=1), [])
        self.assertEqual(self.sample(11, timestamp_ns=5000, pc_read_ns=1)[0]["kind"], "connected")
        previous = self.stream.last_progress_ns
        self.assertEqual(self.sample(0, timestamp_ns=5001), [])
        self.assertEqual(self.stream.last_progress_ns, previous)

    def test_legacy_timestamp_fields_are_supported(self):
        baseline = dict(timestamp_ns=10, pc_read_ns=self.now, valid=False)
        self.assertEqual(self.stream.update(baseline, now_ns=self.now), [])
        self.now += 1
        events = self.stream.update(dict(timestamp_ns=11, pc_read_ns=self.now), now_ns=self.now)
        self.assertEqual(events[0]["source_timestamp_ns"], 11)
        self.assertTrue(self.stream.online)

    def test_none_never_establishes_a_connection(self):
        for _ in range(3):
            self.now += 2_000_000_000
            self.assertEqual(self.stream.update(None, now_ns=self.now), [])
        self.assertFalse(self.stream.online)
        self.assertEqual(self.stream.generation, 0)

    def test_duplicate_timestamps_expire_at_threshold_once(self):
        self.connect()
        progress = self.stream.last_progress_ns
        self.assertEqual(self.sample(1001, advance_ms=999), [])
        events = self.sample(1001, advance_ms=1)
        self.assertEqual(events, [dict(kind="disconnected", reason="stream_timeout", generation=1,
                                       timestamp_ns=self.now, source_timestamp_ns=1001)])
        self.assertFalse(self.stream.online)
        self.assertEqual(self.stream.last_progress_ns, progress)
        self.assertEqual(self.sample(1001, advance_ms=1001), [])
        self.assertEqual(self.stream.update(None, now_ns=self.now + 2_000_000_000), [])

    def test_new_progress_after_timeout_reconnects_but_old_cache_does_not(self):
        self.connect()
        self.now += 1_000_000_000
        self.assertEqual(self.stream.update(None, now_ns=self.now)[0]["kind"], "disconnected")
        self.assertEqual(self.sample(1001), [])
        events = self.sample(1002)
        self.assertEqual(events[0]["kind"], "connected")
        self.assertEqual(events[0]["reason"], "stream_resumed")
        self.assertEqual(events[0]["generation"], 2)
        self.assertTrue(self.stream.online)

    def test_polling_gap_with_forward_progress_emits_loss_and_resume(self):
        self.connect()
        events = self.sample(2000, advance_ms=1000)
        self.assertEqual([(e["kind"], e["generation"]) for e in events],
                         [("disconnected", 1), ("connected", 2)])
        self.assertTrue(self.stream.online)

    def test_two_low_increasing_samples_confirm_new_epoch(self):
        self.connect()
        self.assertEqual(self.sample(10), [])
        self.assertTrue(self.stream.online)
        events = self.sample(11)
        self.assertEqual([(e["kind"], e["generation"]) for e in events],
                         [("disconnected", 1), ("connected", 2)])
        self.assertEqual(events[0]["source_timestamp_ns"], 1001)
        self.assertEqual(events[1]["source_timestamp_ns"], 11)
        self.assertEqual(events[0]["timestamp_ns"], events[1]["timestamp_ns"])
        self.assertTrue(all(e["reason"] == "timestamp_reset_confirmed" for e in events))
        self.assertEqual(self.sample(12), [])
        self.assertEqual(self.stream.generation, 2)

    def test_one_reordered_low_frame_then_old_high_watermark_cancels_reset(self):
        self.connect()
        self.assertEqual(self.sample(10), [])
        self.assertEqual(self.sample(1001), [])
        self.assertEqual(self.sample(11), [])
        self.assertEqual(self.stream.generation, 1)
        self.assertEqual(self.sample(1002), [])
        self.assertEqual(self.stream.generation, 1)

    def test_low_duplicates_are_not_forward_progress(self):
        self.connect()
        self.assertEqual(self.sample(10), [])
        self.assertEqual(self.sample(10), [])
        self.assertEqual(self.stream.generation, 1)
        self.assertEqual(self.sample(11)[1]["generation"], 2)

    def test_low_epoch_reconnect_after_loss_still_needs_two_increasing_samples(self):
        self.connect()
        self.now += 1_000_000_000
        self.stream.update(None, now_ns=self.now)
        self.assertEqual(self.sample(10), [])
        self.assertFalse(self.stream.online)
        self.assertEqual(self.sample(10), [])
        events = self.sample(11)
        self.assertEqual([(e["kind"], e["generation"]) for e in events], [("connected", 2)])

    def test_decreasing_low_samples_need_a_new_forward_pair(self):
        self.connect()
        self.assertEqual(self.sample(10), [])
        self.assertEqual(self.sample(5), [])
        events = self.sample(6)
        self.assertEqual([e["kind"] for e in events], ["disconnected", "connected"])
        self.assertEqual(events[1]["source_timestamp_ns"], 6)

    def test_expired_low_candidate_cannot_confirm_reset_alone(self):
        self.connect()
        self.assertEqual(self.sample(10), [])
        events = self.sample(11, advance_ms=1000)
        self.assertEqual([e["kind"] for e in events], ["disconnected"])
        self.assertFalse(self.stream.online)
        self.assertEqual(self.sample(12)[0]["kind"], "connected")

    def test_bad_raw_timestamps_do_not_disconnect_immediately_or_refresh_progress(self):
        self.connect()
        progress = self.stream.last_progress_ns
        for bad in (0, -1, None, True, 1002.0, "1002", float("nan"), [], {}):
            with self.subTest(timestamp=bad):
                self.assertEqual(self.sample(bad), [])
                self.assertTrue(self.stream.online)
                self.assertEqual(self.stream.last_progress_ns, progress)
        self.now = progress + 1_000_000_000
        events = self.stream.update({"valid": False, "error": "SDK unavailable"}, now_ns=self.now)
        self.assertEqual(events[0]["kind"], "disconnected")

    def test_stale_future_or_malformed_receipts_are_not_evidence(self):
        self.sample(10)
        for bad in (self.now - 1_000_000_001, self.now + 1, 0, -1, None, True,
                    1.5, "1000", float("nan")):
            with self.subTest(receipt=bad):
                events = self.stream.update(dict(stream_timestamp_ns=11, stream_pc_read_ns=bad),
                                            now_ns=self.now)
                self.assertEqual(events, [])
                self.assertFalse(self.stream.online)
        self.assertEqual(self.sample(11)[0]["kind"], "connected")

    def test_old_pc_receipt_cannot_reorder_current_evidence(self):
        self.connect()
        old_receipt = self.now - 1
        self.assertEqual(self.sample(1002), [])
        previous = self.stream.last_progress_ns
        self.assertEqual(self.stream.update(dict(stream_timestamp_ns=10, stream_pc_read_ns=old_receipt),
                                            now_ns=self.now), [])
        self.assertEqual(self.sample(11), [])
        self.assertEqual(self.stream.generation, 1)
        self.assertEqual(previous + 10_000_000, self.now)

    def test_timeout_uses_receipt_time_instead_of_delayed_observer_time(self):
        self.sample(10)
        receipt = self.now + 1
        self.now += 100_000_000
        event = self.stream.update(dict(stream_timestamp_ns=11, stream_pc_read_ns=receipt),
                                   now_ns=self.now)[0]
        self.assertEqual(event["timestamp_ns"], self.now)
        self.assertEqual(self.stream.last_progress_ns, receipt)
        self.now = receipt + 1_000_000_000
        self.assertEqual(self.stream.update(None, now_ns=self.now)[0]["kind"], "disconnected")

    def test_default_now_uses_monotonic_clock(self):
        with patch("teleop_toolkit.xr_recording_stream.time.monotonic_ns", return_value=self.now):
            self.assertEqual(self.stream.update(dict(timestamp_ns=10, pc_read_ns=self.now)), [])
        self.now += 1
        with patch("teleop_toolkit.xr_recording_stream.time.monotonic_ns", return_value=self.now):
            self.assertEqual(self.stream.update(dict(timestamp_ns=11, pc_read_ns=self.now))[0]["kind"],
                             "connected")

    def test_invalid_timeout_is_rejected(self):
        for value in (0, -1, True, None, "1000", float("nan"), float("inf"), 1e-10):
            with self.subTest(timeout=value), self.assertRaises(ValueError):
                XRRecordingStream(timeout_ms=value)


if __name__ == "__main__":
    unittest.main()
