"""Response improvements retain clutch, endpoint, buttons and bounded motion."""
from copy import deepcopy
import io
import json
from pathlib import Path
import tempfile
import threading
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import numpy as np

from teleop_toolkit.config import load_config, validate_config
from teleop_toolkit.control import ControlEngine
from teleop_toolkit.hardware import XRFrame, XrSource, InputUnavailable
from teleop_toolkit.mapping import SessionMapper
from teleop_toolkit.mode_control import refreshed_motion_controls
from teleop_toolkit.math3d import Pose, angle_between, euler_to_quat, pose_from_xr
from teleop_toolkit.recording import SessionRecorder
from teleop_toolkit.telemetry import AsyncTelemetryWriter
import test_hardware as hardware_tests


ROOT = Path(__file__).resolve().parents[1]


def hand(yaw=0., position=(.2, .5, -.3)):
    q = euler_to_quat([0., 0., np.deg2rad(yaw)])
    return np.r_[position, q[1:], q[0]]


def mapper(**overrides):
    options = dict(tool_axes_in_controller=np.eye(3), scale=1.,
                   rotation_deadband_deg=1., rotation_alpha=.25,
                   rotation_filter=dict(adaptive=True, speed_coefficient=.1,
                                        derivative_cutoff_hz=1.))
    options.update(overrides)
    result = SessionMapper(**options)
    origin = Pose(np.zeros(3), np.array([1., 0., 0., 0.]))
    result.calibrate(hand(), origin)
    result.update(hand(), True, origin, sample_timestamp_ns=1_000_000_000)
    return result, origin


class AdaptiveRotationTests(unittest.TestCase):
    def test_fast_turn_has_less_lag_without_translation_or_endpoint_changes(self):
        adaptive, origin = mapper()
        fixed, _ = mapper(rotation_filter={})
        errors = [[], []]
        for i in range(1, 101):
            raw = hand(i * .46, (.2 + i * .001, .5, -.3))
            for j, current in enumerate((adaptive, fixed)):
                target = current.update(raw, True, origin,
                    sample_timestamp_ns=1_000_000_000 + i * 20_000_000)
                errors[j].append(np.rad2deg(angle_between(
                    target.quaternion, euler_to_quat([0, 0, np.deg2rad(i * .46)]))))
                np.testing.assert_allclose(target.position, [i * .001, 0, 0], atol=1e-14)
        self.assertLess(np.median(errors[0][-30:]), .7 * np.median(errors[1][-30:]))
        for i in range(101, 181):
            target = adaptive.update(raw, True, origin,
                sample_timestamp_ns=1_000_000_000 + i * 20_000_000)
        self.assertLess(np.rad2deg(angle_between(target.quaternion,
                           euler_to_quat([0, 0, np.deg2rad(46.)]))), 1e-6)

    def test_deadband_and_quaternion_sign_are_preserved(self):
        a, origin = mapper()
        b, _ = mapper()
        for i in range(1, 101):
            raw = hand(.8 if i < 40 else 12.)
            reversed_raw = raw.copy()
            reversed_raw[3:] *= -1 if i % 2 else 1
            stamp = 1_000_000_000 + i * 20_000_000
            first = a.update(raw, True, origin, sample_timestamp_ns=stamp)
            second = b.update(reversed_raw, True, origin, sample_timestamp_ns=stamp)
            self.assertLess(angle_between(first.quaternion, second.quaternion), 1e-12)
            if i < 40:
                self.assertLess(angle_between(first.quaternion, origin.quaternion), 1e-12)

    def test_stationary_noise_retains_smoothing(self):
        a, origin = mapper(rotation_deadband_deg=0)
        b, _ = mapper(rotation_deadband_deg=0, rotation_filter={})
        magnitudes = [[], []]
        for i in range(1, 101):
            for j, current in enumerate((a, b)):
                target = current.update(hand(.1 * (-1) ** i), True, origin,
                    sample_timestamp_ns=1_000_000_000 + i * 20_000_000)
                magnitudes[j].append(angle_between(target.quaternion, origin.quaternion))
        self.assertLess(np.mean(magnitudes[0][-50:]), 1.05 * np.mean(magnitudes[1][-50:]))

    def test_time_based_filter_matches_at_equal_elapsed_time(self):
        outputs = []
        for times in ((20, 40, 60, 80, 100), (10, 45, 65, 100)):
            current, origin = mapper(rotation_filter=dict(adaptive=True, speed_coefficient=0))
            for elapsed_ms in times:
                target = current.update(hand(10), True, origin,
                    sample_timestamp_ns=1_000_000_000 + elapsed_ms * 1_000_000)
            outputs.append(target)
        # The shared SLERP helper uses normalized lerp at tiny angles.
        self.assertLess(np.rad2deg(angle_between(outputs[0].quaternion,
                                                outputs[1].quaternion)), .0001)

    def test_clutch_reengagement_resets_velocity_and_has_no_jump(self):
        current, origin = mapper()
        current.update(hand(40), True, origin, sample_timestamp_ns=1_020_000_000)
        current.release()
        actual = Pose(np.array([.4, -.1, .6]), euler_to_quat([.1, .2, .3]))
        target = current.update(hand(90), True, actual, sample_timestamp_ns=2_000_000_000)
        np.testing.assert_array_equal(target.position, actual.position)
        self.assertLess(angle_between(target.quaternion, actual.quaternion), 1e-12)
        np.testing.assert_array_equal(current._rotation_velocity, np.zeros(3))

    def test_nonadvancing_rotation_timestamp_is_rejected(self):
        for stamp in (1_000_000_000, 999_000_000, False, -1, 0):
            with self.subTest(stamp=stamp):
                current, origin = mapper()
                with self.assertRaises(ValueError):
                    current.update(hand(5), True, origin, sample_timestamp_ns=stamp)


class RefreshInputTests(unittest.TestCase):
    def frame(self, stamp, *, grip=1., trigger=0., a=False, b=False, yaw=0.):
        return XRFrame(stamp, hand(yaw), grip, trigger, a, b)

    def refresh(self, first, second):
        source = XrSource()
        with patch.object(source, 'read', return_value=second):
            return source.refresh(first, grip_threshold=.9)

    def test_new_pose_is_used_when_buttons_are_stable(self):
        first, second = self.frame(100), self.frame(200, yaw=2.)
        self.assertIs(self.refresh(first, second), second)

    def test_observed_a_b_trigger_and_grip_edges_are_kept(self):
        cases = [(dict(a=True), dict()), (dict(b=True), dict()),
                 (dict(trigger=1.), dict()), (dict(grip=0.), dict(grip=1.))]
        for before, after in cases:
            with self.subTest(before=before):
                first = self.frame(100, **before)
                self.assertIs(self.refresh(first, self.frame(200, **after)), first)

    def test_release_during_feedback_takes_priority(self):
        latest = self.frame(200, grip=0.)
        self.assertIs(self.refresh(self.frame(100), latest), latest)

    def test_timestamp_regression_during_feedback_invalidates_tracking(self):
        with self.assertRaisesRegex(InputUnavailable, 'timestamp regressed'):
            self.refresh(self.frame(100), self.frame(50))

    def test_unchanged_timestamp_does_not_invent_new_sample(self):
        first = self.frame(100)
        self.assertIs(self.refresh(first, self.frame(100, yaw=1.)), first)

    def test_refresh_failure_is_not_replaced_with_old_pose(self):
        source = XrSource()
        with patch.object(source, 'read', side_effect=InputUnavailable('tracking lost')):
            with self.assertRaises(InputUnavailable):
                source.refresh(self.frame(100), grip_threshold=.9)

    def test_left_y_edge_is_kept_and_invalid_motion_sample_wins(self):
        previous = dict(valid=True, timestamp_ns=100, left_y=True)
        latest = dict(valid=True, timestamp_ns=200, left_y=False)
        self.assertIs(refreshed_motion_controls(previous, latest), previous)
        invalid = dict(latest, valid=False)
        self.assertIs(refreshed_motion_controls(previous, invalid), invalid)
        regression = dict(latest, timestamp_ns=50)
        self.assertFalse(refreshed_motion_controls(previous, regression)['valid'])

    def test_initial_reset_or_pose_jump_cannot_be_hidden_by_refresh(self):
        config = load_config(ROOT / 'config.full-function.template.yaml')
        engine = ControlEngine(config, None)
        engine.last_stamp = 100
        engine.last_pose = pose_from_xr(hand())
        self.assertTrue(engine.can_refresh_input(self.frame(200)))
        self.assertFalse(engine.can_refresh_input(self.frame(50)))
        self.assertFalse(engine.can_refresh_input(self.frame(200, yaw=90)))
        moved = self.frame(200)
        moved.right_pose[0] += .2
        self.assertFalse(engine.can_refresh_input(moved))


class FollowProfileTests(unittest.TestCase):
    def test_profile_retains_functions_mapping_and_motion_guards(self):
        config = load_config(ROOT / 'config.full-function.template.yaml')
        self.assertEqual(config['control']['scale_factor'], .7)
        self.assertEqual(config['control']['rate_hz'], 50)
        self.assertTrue(config['control']['fine']['enabled'])
        self.assertTrue(config['control']['gripper_enabled'])
        self.assertTrue(config['recording']['episodes']['enabled'])
        self.assertEqual(config['control']['fine']['axis_signs']['left_x'], -1)
        self.assertEqual(config['safety']['pose_progress_policy'], 'independent')
        self.assertEqual(config['control']['fine']['axis_signs']['right_x'], -1)
        self.assertTrue(config['control']['fine']['wait_for_feedback'])
        for key, value in dict(max_linear_speed_m_s=.06, max_angular_speed_deg_s=18.,
                max_joint_velocity_deg_s=24., max_joint_step_deg=.48,
                max_joint_tracking_error_deg=5, joint_limit_margin_deg=10,
                stop_confirmation_timeout_s=2.5, xr_timeout_ms=200).items():
            self.assertEqual(config['safety'][key], value)

    def test_invalid_filter_and_telemetry_values_are_rejected(self):
        changes = [('control', 'rotation_filter', None),
                   ('control', 'rotation_filter', {'adaptive': 'true'}),
                   ('control', 'rotation_filter', {'speed_coefficient': -1}),
                   ('control', 'rotation_filter', {'speed_coefficient': float('nan')}),
                   ('control', 'rotation_filter', {'derivative_cutoff_hz': False}),
                   ('control', 'refresh_input_after_feedback', 1),
                   ('recording', 'telemetry', []),
                   ('recording', 'telemetry', {'async': 'true'}),
                   ('recording', 'telemetry', {'queue_size': True}),
                   ('recording', 'telemetry', {'queue_size': 15})]
        baseline = load_config(ROOT / 'config.full-function.template.yaml')
        for section, key, value in changes:
            with self.subTest(key=key, value=value):
                config = deepcopy(baseline)
                config[section][key] = value
                with self.assertRaises(ValueError):
                    validate_config(config)


class FeedbackSchedulingTests(unittest.TestCase):
    def backend(self):
        arm = hardware_tests.FakeArm()
        vendor = hardware_tests.vendor
        sdk = SimpleNamespace(RoboticArm=lambda mode: arm,
            rm_thread_mode_e=vendor.rm_thread_mode_e, Algo=vendor.Algo,
            rm_robot_arm_model_e=vendor.rm_robot_arm_model_e, rm_force_type_e=vendor.rm_force_type_e,
            rm_dh_t=vendor.rm_dh_t, rm_frame_t=vendor.rm_frame_t,
            rm_inverse_kinematics_params_t=vendor.rm_inverse_kinematics_params_t)
        backend = hardware_tests.RealManBackend({'ip': 'mock.invalid'}, sdk=sdk)
        self.addCleanup(backend.close)
        return backend, arm

    def test_status_and_gripper_refresh_are_staggered_without_older_cache(self):
        backend, arm = self.backend()
        now = [1_000_000_000]
        with patch('teleop_toolkit.hardware.time.monotonic_ns', side_effect=lambda: now[0]):
            backend.connect()
            with patch.object(arm, 'rm_get_arm_run_mode', wraps=arm.rm_get_arm_run_mode) as mode, \
                 patch.object(arm, 'rm_get_gripper_state', wraps=arm.rm_get_gripper_state) as gripper:
                now[0] += 60_000_000
                backend.read()
                self.assertEqual((mode.call_count, gripper.call_count), (0, 1))
                now[0] += 40_000_000
                backend.read()
                self.assertEqual((mode.call_count, gripper.call_count), (1, 1))
                now[0] += 60_000_000
                backend.read()
                self.assertEqual((mode.call_count, gripper.call_count), (1, 2))
                self.assertLessEqual(backend._gripper_refresh_interval_ns, 100_000_000)

    def test_coincident_expiry_restaggers_and_gripper_error_is_still_rejected(self):
        backend, arm = self.backend()
        now = [1_000_000_000]
        with patch('teleop_toolkit.hardware.time.monotonic_ns', side_effect=lambda: now[0]):
            backend.connect()
            now[0] += 110_000_000
            backend.read()
            self.assertEqual(backend._gripper_refresh_interval_ns, 50_000_000)
            now[0] += 60_000_000
            with patch.object(arm, 'rm_get_gripper_state', return_value=(0, {'error': 1})):
                with self.assertRaisesRegex(RuntimeError, 'gripper state'):
                    backend.read()


class BlockingStream(io.StringIO):
    def __init__(self, *, fail=False):
        super().__init__()
        self.started, self.finish = threading.Event(), threading.Event()
        self.fail = fail
        self.saved = None

    def write(self, value):
        self.started.set()
        if self.fail:
            raise OSError('synthetic disk failure')
        if not self.finish.wait(5):
            raise TimeoutError('test writer not released')
        return super().write(value)

    def close(self):
        self.saved = self.getvalue()
        super().close()


class AsyncTelemetryTests(unittest.TestCase):
    def test_writer_cannot_create_an_unbounded_queue(self):
        for value in (0, -1, True, None, 8193):
            with self.subTest(value=value), self.assertRaises(ValueError):
                AsyncTelemetryWriter({}, queue_size=value)

    def test_disk_wait_does_not_block_admission_and_full_queue_is_visible(self):
        stream = BlockingStream()
        writer = AsyncTelemetryWriter({'states': stream}, queue_size=1)
        try:
            self.assertTrue(writer.submit('states', {'i': 0}))
            self.assertTrue(stream.started.wait(1))
            self.assertTrue(writer.submit('states', {'i': 1}))
            self.assertFalse(writer.submit('states', {'i': 2}))
            self.assertIn('full', writer.error)
        finally:
            stream.finish.set()
            status = writer.close()
        self.assertEqual(status['written'], 2)
        self.assertEqual(status['rejected'], 1)
        self.assertEqual(status['incomplete_records'], 1)
        self.assertEqual([json.loads(x)['i'] for x in stream.saved.splitlines()], [0, 1])

    def test_io_exception_is_exposed_and_worker_closes(self):
        stream = BlockingStream(fail=True)
        writer = AsyncTelemetryWriter({'states': stream})
        writer.submit('states', {})
        self.assertTrue(stream.started.wait(1))
        status = writer.close()
        self.assertTrue(status['worker_finished'])
        self.assertIn('synthetic disk failure', status['error'])
        self.assertEqual(status['incomplete_records'], 1)

    def test_recorder_drains_in_order_and_snapshots_mutable_values(self):
        with tempfile.TemporaryDirectory() as directory:
            recorder = SessionRecorder(directory, {}, telemetry_config={'async': True})
            values = np.zeros(6)
            for i in range(100):
                values[0] = i
                recorder.state({'pc_monotonic_ns': i + 1, 'joint_deg': values})
                if i % 5 == 0:
                    recorder.event({'index': i}, timestamp_ns=i + 1)
            values[:] = -1000
            recorder.close(result='completed')
            rows = [json.loads(x) for x in (recorder.path / 'states.jsonl').read_text().splitlines()]
            events = [json.loads(x) for x in (recorder.path / 'events.jsonl').read_text().splitlines()]
            status = json.loads((recorder.path / 'session.json').read_text())
        self.assertEqual([r['joint_deg'][0] for r in rows], list(range(100)))
        self.assertEqual([r['index'] for r in events], list(range(0, 100, 5)))
        self.assertEqual(status['telemetry']['written'], 120)
        self.assertIsNone(status['telemetry']['error'])
        self.assertEqual(status['result'], 'completed')


if __name__ == '__main__':
    unittest.main()
