"""Fine-control input adapter checks using cached getter mocks only."""
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import numpy as np

from teleop_toolkit.hardware import XrSource


class AxisSDK:
    def __init__(self, *, right=(0., 0.), left=(0., 0.), y=False, stamps=(100, 100)):
        self.right, self.left, self.y = right, left, y
        self.stamps = iter(stamps)
        self.calls = []

    def get_time_stamp_ns(self):
        self.calls.append("timestamp")
        return next(self.stamps)

    def get_right_axis(self):
        self.calls.append("right_axis")
        return self.right

    def get_left_axis(self):
        self.calls.append("left_axis")
        return self.left

    def get_Y_button(self):
        self.calls.append("Y")
        return self.y


class MotionInputTests(unittest.TestCase):
    def source(self, sdk):
        source = XrSource(sdk=sdk)
        # Do not call init/connect: all getters below are synthetic caches.
        source.connected = True
        return source

    def test_preserves_signed_axes_and_physical_y_with_consistent_cache_time(self):
        sdk = AxisSDK(right=(np.float32(-.8), np.int64(1)), left=[.2, -.5], y=np.bool_(True))
        with patch("teleop_toolkit.hardware.time.monotonic_ns", return_value=123456):
            row = self.source(sdk).read_motion_controls()
        self.assertTrue(row["valid"])
        self.assertAlmostEqual(row["right_axis"][0], -.8)
        self.assertEqual(row["right_axis"][1], 1.)
        self.assertEqual(row["left_axis"], [.2, -.5])
        self.assertIs(row["left_y"], True)
        self.assertEqual(row["timestamp_ns"], 100)
        self.assertEqual(row["stream_timestamp_ns"], 100)
        self.assertEqual(row["pc_read_ns"], 123456)
        self.assertEqual(row["stream_pc_read_ns"], 123456)
        self.assertEqual(row["read_attempts"], 1)
        self.assertEqual(row["coherence_retries"], 0)
        self.assertEqual(sdk.calls, ["timestamp", "right_axis", "left_axis", "Y", "timestamp"])

    def test_default_zero_cache_without_source_timestamp_is_not_ready(self):
        row = self.source(AxisSDK(stamps=(0, 0))).read_motion_controls()
        self.assertFalse(row["valid"])
        self.assertEqual(row["timestamp_ns"], 0)
        self.assertIsNone(row["right_axis"])
        self.assertIsNone(row["left_axis"])
        self.assertIsNone(row["left_y"])
        self.assertIn("positive integer", row["error"])

    def test_actual_centered_axes_remain_valid_with_a_positive_timestamp(self):
        row = self.source(AxisSDK()).read_motion_controls()
        self.assertTrue(row["valid"])
        self.assertEqual(row["right_axis"], [0., 0.])
        self.assertEqual(row["left_axis"], [0., 0.])

    def test_repeated_packet_changes_exhaust_three_attempts_and_invalidate_sample(self):
        sdk = AxisSDK(right=(1., 0.), y=True, stamps=(100, 101, 101, 102, 102, 103))
        row = self.source(sdk).read_motion_controls()
        self.assertFalse(row["valid"])
        self.assertEqual(row["stream_timestamp_ns"], 103)
        self.assertIsNone(row["right_axis"])
        self.assertIsNone(row["left_y"])
        self.assertIn("timestamp changed", row["error"])
        self.assertEqual(row["read_attempts"], 3)
        self.assertEqual(row["coherence_retries"], 2)
        self.assertEqual(sdk.calls.count("right_axis"), 3)
        self.assertEqual(sdk.calls.count("timestamp"), 6)

    def test_forward_packet_change_retries_entire_sample_and_returns_only_new_values(self):
        sdk = AxisSDK(stamps=(100, 101, 101, 101))
        sdk.get_right_axis = Mock(side_effect=[(1., 0.), (-.25, .8)])
        sdk.get_left_axis = Mock(side_effect=[(.2, -.4), (.7, -.1)])
        sdk.get_Y_button = Mock(side_effect=[True, False])
        row = self.source(sdk).read_motion_controls()
        self.assertTrue(row["valid"])
        self.assertEqual(row["timestamp_ns"], 101)
        self.assertEqual(row["right_axis"], [-.25, .8])
        self.assertEqual(row["left_axis"], [.7, -.1])
        self.assertIs(row["left_y"], False)
        self.assertEqual(row["read_attempts"], 2)
        self.assertEqual(row["coherence_retries"], 1)
        self.assertEqual(sdk.get_right_axis.call_count, 2)
        self.assertEqual(sdk.get_left_axis.call_count, 2)
        self.assertEqual(sdk.get_Y_button.call_count, 2)
        self.assertNotIn("error", row)

    def test_third_attempt_may_succeed_after_two_forward_changes(self):
        sdk = AxisSDK(stamps=(100, 101, 101, 102, 102, 102))
        row = self.source(sdk).read_motion_controls()
        self.assertTrue(row["valid"])
        self.assertEqual(row["timestamp_ns"], 102)
        self.assertEqual(row["read_attempts"], 3)

    def test_timestamp_regression_within_bracket_never_retries(self):
        sdk = AxisSDK(stamps=(101, 100, 100, 100))
        row = self.source(sdk).read_motion_controls()
        self.assertFalse(row["valid"])
        self.assertIn("regressed during read", row["error"])
        self.assertEqual(row["read_attempts"], 1)
        self.assertEqual(sdk.calls.count("timestamp"), 2)
        self.assertIsNone(row["right_axis"])

    def test_timestamp_regression_between_attempts_cannot_be_hidden_by_later_stability(self):
        sdk = AxisSDK(stamps=(100, 101, 99, 99))
        row = self.source(sdk).read_motion_controls()
        self.assertFalse(row["valid"])
        self.assertIn("regressed between read attempts", row["error"])
        self.assertEqual(row["read_attempts"], 2)
        self.assertEqual(sdk.calls.count("right_axis"), 1)
        self.assertEqual(sdk.calls.count("timestamp"), 3)
        self.assertIsNone(row["right_axis"])

    def test_malformed_axes_or_button_do_not_retry_even_when_packet_changes(self):
        for options in (dict(right=(float('nan'), 0.)), dict(left=(1.01, 0.)), dict(y='true')):
            with self.subTest(options=options):
                sdk = AxisSDK(stamps=(100, 101, 101, 101), **options)
                row = self.source(sdk).read_motion_controls()
                self.assertFalse(row["valid"])
                self.assertEqual(row["read_attempts"], 1)
                self.assertEqual(sdk.calls.count("timestamp"), 2)
                self.assertIsNone(row["right_axis"])

    def test_zero_or_malformed_timestamp_never_retries_even_with_later_valid_values(self):
        for stamps in ((0, 100, 100, 100), (100, 0, 100, 100), (True, 100, 100, 100), (100, None, 100, 100)):
            with self.subTest(stamps=stamps):
                sdk = AxisSDK(stamps=stamps)
                row = self.source(sdk).read_motion_controls()
                self.assertFalse(row["valid"])
                self.assertIn("positive integer", row["error"])
                self.assertEqual(row["read_attempts"], 1)
                self.assertLessEqual(sdk.calls.count("timestamp"), 2)

    def test_retry_does_not_reuse_prior_call_axes_after_getter_failure(self):
        sdk = AxisSDK(right=(1., 0.), stamps=(100, 100, 101, 102, 102, 102))
        source = self.source(sdk)
        self.assertTrue(source.read_motion_controls()["valid"])
        sdk.get_right_axis = Mock(side_effect=[(-1., 0.), RuntimeError('cache fault')])
        row = source.read_motion_controls()
        self.assertFalse(row["valid"])
        self.assertIn('cache fault', row["error"])
        self.assertIsNone(row["right_axis"])
        self.assertIsNone(row["left_axis"])
        self.assertIsNone(row["left_y"])
        self.assertEqual(row["read_attempts"], 2)

    def test_malformed_source_timestamps_are_rejected(self):
        for stamp in (True, np.bool_(True), -1, None, 1.5, "100"):
            for stamps in ((stamp, 100), (100, stamp)):
                with self.subTest(stamps=stamps):
                    row = self.source(AxisSDK(stamps=stamps)).read_motion_controls()
                    self.assertFalse(row["valid"])
                    self.assertIsNone(row["right_axis"])

    def test_axes_must_be_exactly_two_finite_normalized_numeric_components(self):
        bad_axes = ((), (0,), (0, 0, 0), [[0], [0]], None, (np.nan, 0),
                    (0, np.inf), (-1.001, 0), (0, 1.001), ("0", 0),
                    (True, .5), (np.bool_(False), 0), (1j, 0))
        for name in ("right", "left"):
            for axes in bad_axes:
                with self.subTest(side=name, axes=axes):
                    row = self.source(AxisSDK(**{name: axes})).read_motion_controls()
                    self.assertFalse(row["valid"])
                    self.assertIsNone(row["right_axis"])
                    self.assertIsNone(row["left_axis"])
                    self.assertIsNone(row["left_y"])

    def test_physical_y_does_not_coerce_malformed_values_to_a_press(self):
        for value in (2, -1, "false", "1", 1., np.float64(0), None, []):
            with self.subTest(value=value):
                row = self.source(AxisSDK(y=value)).read_motion_controls()
                self.assertFalse(row["valid"])
                self.assertIsNone(row["left_y"])

    def test_missing_optional_getters_return_invalid_not_a_centered_sample(self):
        sdk = SimpleNamespace(get_time_stamp_ns=lambda: 100)
        row = self.source(sdk).read_motion_controls()
        self.assertFalse(row["valid"])
        self.assertIn("AttributeError", row["error"])
        self.assertIsNone(row["right_axis"])
        self.assertGreater(row["pc_read_ns"], 0)

    def test_optional_getter_exception_does_not_escape(self):
        sdk = AxisSDK()
        def failing_getter():
            raise RuntimeError("synthetic cache failure")
        sdk.get_left_axis = failing_getter
        row = self.source(sdk).read_motion_controls()
        self.assertFalse(row["valid"])
        self.assertIn("synthetic cache failure", row["error"])

    def test_missing_motion_getters_leave_existing_pose_and_recording_reads_usable(self):
        sdk = SimpleNamespace(
            get_time_stamp_ns=lambda: 100,
            get_right_controller_pose=lambda: [1., 2., 3., 0., 0., 0., 1.],
            get_right_grip=lambda: .3, get_right_trigger=lambda: .2,
            get_A_button=lambda: False, get_B_button=lambda: True,
            get_left_grip=lambda: .4, get_left_trigger=lambda: .1,
            get_X_button=lambda: False, get_Y_button=lambda: True)
        source = self.source(sdk)
        self.assertFalse(source.read_motion_controls()["valid"])
        frame = source.read()
        self.assertEqual(frame.timestamp_ns, 100)
        self.assertTrue(frame.right_b)
        left = source.read_left_controls()
        self.assertTrue(left["valid"])
        self.assertTrue(left["y"])

    def test_disconnected_source_does_not_read_cached_getters(self):
        sdk = AxisSDK()
        source = XrSource(sdk=sdk)
        with self.assertRaisesRegex(RuntimeError, "not connected"):
            source.read_motion_controls()
        self.assertEqual(sdk.calls, [])


if __name__ == "__main__":
    unittest.main()
