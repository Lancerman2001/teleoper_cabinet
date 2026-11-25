"""Recording input and query timing checks; no SDK/device is initialized."""
import unittest
from unittest.mock import patch

import numpy as np

from teleop_toolkit.hardware import RealManBackend, RobotSnapshot, XRFrame, XrSource
from teleop_toolkit.math3d import Pose


class FakeXrSdk:
    def __init__(self, **values):
        self.values = values
        self.calls = []

    def _get(self, name, default):
        self.calls.append(name)
        value = self.values.get(name, default)
        if isinstance(value, Exception):
            raise value
        return value() if callable(value) else value

    def get_time_stamp_ns(self):
        return self._get("timestamp", 123_456_789)

    def get_left_grip(self):
        return self._get("left_grip", .8)

    def get_left_trigger(self):
        return self._get("left_trigger", .6)

    def get_left_controller_pose(self):
        return self._get("left_pose", [.1, .2, .3, 0, 0, 0, 1])

    def get_X_button(self):
        return self._get("left_x", True)

    def get_Y_button(self):
        return self._get("left_y", 0)

    def get_right_controller_pose(self):
        return self._get("right_pose", [.1, .2, .3, 0, 0, 0, 1])

    def get_right_grip(self):
        return self._get("right_grip", .4)

    def get_right_trigger(self):
        return self._get("right_trigger", .2)

    def get_A_button(self):
        return self._get("right_a", True)

    def get_B_button(self):
        return self._get("right_b", False)


class LeftRecordingInputTests(unittest.TestCase):
    def source(self, **values):
        sdk = FakeXrSdk(**values)
        source = XrSource(sdk=sdk)
        source.connected = True
        return source, sdk

    def test_left_controls_do_not_depend_on_right_pose_or_read_it(self):
        source, sdk = self.source(right_pose=RuntimeError("right pose unavailable"))
        with patch("teleop_toolkit.hardware.time.monotonic_ns", return_value=999):
            controls = source.read_left_controls()
        self.assertEqual(controls, {"timestamp_ns": 123_456_789, "pc_read_ns": 999,
                                   "pc_read_started_ns": 999, "pc_read_finished_ns": 999,
                                   "stream_timestamp_ns": 123_456_789, "stream_pc_read_ns": 999,
                                   "valid": True, "grip": .8, "trigger": .6,
                                   "x": True, "y": False})
        self.assertEqual(sdk.calls, ["timestamp", "left_grip", "left_trigger",
                                     "left_x", "left_y", "timestamp"])

    def test_left_getter_failures_are_invalid_instead_of_button_presses(self):
        for name in ("timestamp", "left_grip", "left_trigger", "left_x", "left_y"):
            with self.subTest(getter=name):
                source, _ = self.source(**{name: RuntimeError("unavailable")})
                controls = source.read_left_controls()
                self.assertFalse(controls["valid"])
                self.assertFalse(controls["x"])
                self.assertFalse(controls["y"])
                self.assertIn("unavailable", controls["error"])
                self.assertGreater(controls["pc_read_ns"], 0)
                self.assertEqual(controls["stream_pc_read_ns"], controls["pc_read_ns"])
                self.assertEqual(controls["stream_timestamp_ns"],
                                 0 if name == "timestamp" else 123_456_789)

    def test_left_controls_reject_invalid_ranges_and_types(self):
        bad_controls = (None, -.01, 1.01, float("nan"), float("inf"), True, ".5", [.5])
        bad_buttons = (None, -1, 2, float("nan"), float("inf"), 1.0, "false", [])
        bad_timestamps = (None, 0, -1, True, 1.5, "123", float("nan"))
        for name, values in (("left_grip", bad_controls), ("left_trigger", bad_controls),
                             ("left_x", bad_buttons), ("left_y", bad_buttons),
                             ("timestamp", bad_timestamps)):
            for value in values:
                with self.subTest(getter=name, value=value):
                    source, _ = self.source(**{name: value})
                    controls = source.read_left_controls()
                    self.assertFalse(controls["valid"])
                    self.assertFalse(controls["x"])
                    self.assertFalse(controls["y"])
                    self.assertIn("error", controls)

    def test_changed_timestamp_rejects_non_atomic_button_read(self):
        timestamps = iter([100, 200])
        source, _ = self.source(timestamp=lambda: next(timestamps))
        controls = source.read_left_controls()
        self.assertEqual(controls["timestamp_ns"], 200)
        self.assertEqual(controls["stream_timestamp_ns"], 200)
        self.assertFalse(controls["valid"])
        self.assertFalse(controls["x"])
        self.assertIn("timestamp changed", controls["error"])

    def test_home_read_retries_a_forward_timestamp_change(self):
        timestamps = iter([100, 200, 200, 200])
        source, _ = self.source(timestamp=lambda: next(timestamps))
        controls = source.read_left_controls(for_return_home=True)
        self.assertTrue(controls["valid"])
        self.assertEqual(controls["timestamp_ns"], 200)
        self.assertEqual(controls["return_home_pose"], (.1, .2, .3, 0, 0, 0, 1))

    def test_home_read_reports_only_forward_conflicts_as_transient(self):
        for values, transient in (([100, 200, 200, 300, 300, 400], True), ([200, 100], False)):
            with self.subTest(values=values):
                timestamps = iter(values)
                source, _ = self.source(timestamp=lambda: next(timestamps))
                controls = source.read_left_controls(for_return_home=True)
                self.assertFalse(controls["valid"])
                self.assertIs(controls.get("coherence_miss", False), transient)

    def test_failed_second_timestamp_read_keeps_first_raw_stream_timestamp(self):
        timestamps = iter([100, RuntimeError("second timestamp unavailable")])
        def getter():
            value = next(timestamps)
            if isinstance(value, Exception):
                raise value
            return value
        source, _ = self.source(timestamp=getter)
        controls = source.read_left_controls()
        self.assertFalse(controls["valid"])
        self.assertEqual(controls["timestamp_ns"], 0)
        self.assertEqual(controls["stream_timestamp_ns"], 100)
        self.assertEqual(controls["stream_pc_read_ns"], controls["pc_read_ns"])

    def test_invalid_button_values_keep_usable_raw_stream_timestamp(self):
        source, _ = self.source(left_grip=float("nan"))
        controls = source.read_left_controls()
        self.assertFalse(controls["valid"])
        self.assertEqual(controls["stream_timestamp_ns"], 123_456_789)
        self.assertEqual(controls["stream_pc_read_ns"], controls["pc_read_ns"])

    def test_unconnected_left_read_raises_without_sdk_calls(self):
        sdk = FakeXrSdk()
        with self.assertRaisesRegex(RuntimeError, "not connected"):
            XrSource(sdk=sdk).read_left_controls()
        self.assertEqual(sdk.calls, [])

    def test_existing_right_read_keeps_its_getters_and_values(self):
        source, sdk = self.source(left_grip=RuntimeError("must not read left"))
        frame = source.read()
        self.assertEqual(sdk.calls, ["right_pose", "right_grip", "right_trigger",
                                     "right_a", "right_b", "timestamp"])
        np.testing.assert_array_equal(frame.right_pose, [.1, .2, .3, 0, 0, 0, 1])
        self.assertEqual((frame.timestamp_ns, frame.right_grip, frame.right_trigger,
                          frame.right_a, frame.right_b),
                         (123_456_789, .4, .2, True, False))
        self.assertFalse(frame.left_controls_valid)

    def test_old_positional_xr_frame_construction_is_unchanged(self):
        pose = np.array([.1, .2, .3, 0, 0, 0, 1])
        frame = XRFrame(10, pose, .4, .2, True, False)
        self.assertEqual((frame.right_a, frame.right_b), (True, False))
        self.assertEqual((frame.left_grip, frame.left_trigger, frame.left_x,
                          frame.left_y, frame.left_controls_valid),
                         (0.0, 0.0, False, False, False))


class FakeClock:
    def __init__(self):
        self.now = 1_000_000_000

    def monotonic_ns(self):
        return self.now


class FakeReadArm:
    def __init__(self, clock, gripper_delay_ns):
        self.clock = clock
        self.gripper_delay_ns = gripper_delay_ns
        self.calls = []

    def rm_get_current_arm_state(self):
        self.calls.append("arm_state")
        self.clock.now += 2_000_000
        return 0, {"joint": [1, 2, 3, 4, 5, 6], "pose": [.3, .2, .1, 0, 0, 0],
                   "err": {"err_len": 0, "err": []}}

    def rm_get_arm_run_mode(self):
        self.calls.append("run_mode")
        self.clock.now += 3_000_000
        return 0, 1

    def rm_get_joint_en_state(self):
        self.calls.append("joint_enable")
        self.clock.now += 3_000_000
        return 0, [1] * 6

    def rm_get_gripper_state(self):
        self.calls.append("gripper")
        self.clock.now += self.gripper_delay_ns
        return 0, {"error": 0, "actpos": 1000}


class RobotRecordingTimingTests(unittest.TestCase):
    def snapshot(self, gripper_delay_ns, *, refresh_status=False):
        clock = FakeClock()
        arm = FakeReadArm(clock, gripper_delay_ns)
        backend = RealManBackend({"model": "RML63III-6FB"}, sdk=object())
        # Inject a connected mock handle. No SDK import, connection, or writes.
        backend.connected = True
        backend.arm = arm
        if not refresh_status:
            backend._execution_status_cache = {"run_mode": 1, "joint_enable": [1] * 6,
                                               "sampled_at_monotonic_ns": clock.now}
        with patch("teleop_toolkit.hardware.time.monotonic_ns", clock.monotonic_ns):
            snapshot = backend.read()
        return snapshot, arm

    def test_joint_query_timing_excludes_slow_gripper_query(self):
        fast, _ = self.snapshot(0)
        slow, arm = self.snapshot(250_000_000)
        self.assertEqual(slow.joint_read_started_ns, fast.joint_read_started_ns)
        self.assertEqual(slow.joint_read_finished_ns, fast.joint_read_finished_ns)
        self.assertEqual(slow.joint_read_finished_ns - slow.joint_read_started_ns, 2_000_000)
        self.assertEqual(slow.read_finished_ns - slow.read_started_ns, 252_000_000)
        self.assertEqual(slow.gripper["sampled_at_monotonic_ns"], slow.read_finished_ns)
        self.assertEqual(arm.calls, ["arm_state", "gripper"])
        np.testing.assert_array_equal(slow.joint_deg, [1, 2, 3, 4, 5, 6])

    def test_whole_read_timing_still_includes_execution_status_refresh(self):
        snapshot, arm = self.snapshot(250_000_000, refresh_status=True)
        self.assertEqual(snapshot.read_finished_ns - snapshot.read_started_ns, 258_000_000)
        self.assertEqual(snapshot.joint_read_finished_ns - snapshot.joint_read_started_ns, 2_000_000)
        self.assertEqual(arm.calls, ["arm_state", "run_mode", "joint_enable", "gripper"])
        self.assertGreater(snapshot.execution_status["sampled_at_monotonic_ns"],
                           snapshot.joint_read_finished_ns)

    def test_old_positional_snapshot_construction_is_unchanged(self):
        pose = Pose(np.zeros(3), np.array([1, 0, 0, 0]))
        status = {"run_mode": 1}
        snapshot = RobotSnapshot(np.zeros(6), pose, {}, 10, 20, status)
        self.assertIs(snapshot.execution_status, status)
        self.assertIsNone(snapshot.joint_read_started_ns)
        self.assertIsNone(snapshot.joint_read_finished_ns)


if __name__ == "__main__":
    unittest.main()
