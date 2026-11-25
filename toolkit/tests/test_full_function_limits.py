"""Full-function duration/rate opt-in retains live feedback and stop guards."""
from copy import deepcopy
import io
import json
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import MagicMock, patch

import numpy as np

from teleop_toolkit import hardware
from published_profile import simulated_full_profile
from teleop_toolkit.config import load_config, validate_config
from teleop_toolkit.fine_control import FineIntent, FinePlanner
from teleop_toolkit.planner import ReachabilityPlanner
from teleop_toolkit.math3d import Pose, angle_between, euler_to_quat
from teleop_toolkit.runtime import run_live
from teleop_toolkit.simulation import SimulatedRobot


FULL_RATES = dict(max_linear_speed_m_s=.04, max_angular_speed_deg_s=12,
                  max_joint_velocity_deg_s=16, max_joint_step_deg=.32)
NORMAL_RATES = dict(max_linear_speed_m_s=.02, max_angular_speed_deg_s=6,
                    max_joint_velocity_deg_s=8, max_joint_step_deg=.16)


def full_profile():
    config = deepcopy(load_config())
    config['robot'].update(stop_mode='quick', stop_hold_current_joint=False)
    config['control'].update(backend='joint', arm_enabled=True, gripper_enabled=True,
        trial_mode=True, one_shot_free_workspace=True, full_function_trial=True,
        one_shot_speedup_trial=False, verify_grip_stop=True, scale_factor=1.,
        one_shot_restore_config=config['_config_path'],
        unlimited_motion_budget=True, motion_budget_s=None)
    config['control']['fine'] = dict(enabled=True, axes_confirmed=True,
        linear_speed_m_s=.01, j6_speed_deg_s=6.)
    config['safety'].update(FULL_RATES)
    config['safety'].update(axes_confirmed=False, emergency_stop_confirmed=True,
        joint_limit_margin_deg=10, stop_confirmation_timeout_s=2,
        intent_policy='bounded', command_workspace_margin_m=0,
        workspace={axis: {'min': None, 'max': None} for axis in 'xyz'})
    config['recording']['camera']['enabled'] = False
    config['recording']['episodes'] = dict(enabled=True, mode='rgb')
    return config


class FullFunctionConfigTests(unittest.TestCase):
    def test_live_template_higher_rates_generate_bounded_coarse_and_fine_steps(self):
        config = simulated_full_profile()
        validate_config(config, motion=True)
        robot = SimulatedRobot()
        q = np.zeros(6)
        measured = robot.fk(q)
        planner = ReachabilityPlanner(robot.solve_ik, robot.lower_deg, robot.upper_deg,
            dict(config['safety'], control_rate_hz=config['control']['rate_hz']))
        planner.reset(measured, q)
        target = Pose(measured.position + [0., 0., .005], measured.quaternion)
        translation = planner.plan(target, measured, q, .02)
        self.assertTrue(translation.accepted)
        self.assertAlmostEqual(np.linalg.norm(translation.pose.position-measured.position), .0012)
        planner.reset(measured, q)
        target = Pose(measured.position, euler_to_quat([0., 0., np.deg2rad(1.)]))
        rotation = planner.plan(target, measured, q, .02)
        self.assertTrue(rotation.accepted)
        self.assertAlmostEqual(np.rad2deg(angle_between(rotation.pose.quaternion, measured.quaternion)),
                               .36, delta=2e-6)
        options = config['control']['fine']
        fine = FinePlanner(planner, robot.fk, linear_speed_m_s=options['linear_speed_m_s'],
            j6_speed_deg_s=options['j6_speed_deg_s'],
            **{key: options[key] for key in ('max_linear_speed_m_s', 'max_angular_speed_deg_s',
                'max_joint_velocity_deg_s', 'max_joint_step_deg',
                'max_position_lead_m', 'max_orientation_lead_deg', 'wait_for_feedback')})
        for axis in ('right_y', 'right_x'):
            with self.subTest(axis=axis):
                planner.reset(measured, q)
                result = fine.plan(FineIntent(axis, 1.), measured, q, .02)
                self.assertTrue(result.accepted)
                if axis == 'right_y':
                    self.assertAlmostEqual(np.linalg.norm(result.pose.position-measured.position), .0064)
                else:
                    self.assertAlmostEqual(abs(result.joint_deg[5]), 2.4)
                self.assertLessEqual(np.max(np.abs(result.joint_deg-q)), 2.56+1e-9)
                for key in FULL_RATES:
                    self.assertEqual(getattr(planner, key), config['safety'][key])

        # A delayed J6 can advance past the previous 3.2° planning boundary.
        previous_target = q.copy()
        previous_target[5] = -3.2
        planner.reset(robot.fk(previous_target), previous_target)
        j6_intent = FineIntent('right_x', 1.)
        result = fine.plan(j6_intent, measured, q, .02)
        self.assertTrue(result.accepted)
        self.assertAlmostEqual(result.joint_deg[5], -3.8)

        previous_target[5] = -4.9
        planner.reset(robot.fk(previous_target), previous_target)
        result = fine.plan(j6_intent, measured, q, .02)
        self.assertEqual(result.status, 'fine_waiting_for_feedback')
        np.testing.assert_array_equal(result.joint_deg, previous_target)

        previous_target[5] = -5.1
        planner.reset(robot.fk(previous_target), previous_target)
        result = fine.plan(j6_intent, measured, q, .02)
        self.assertFalse(result.accepted)
        self.assertEqual(result.status, 'joint_tracking_error')

        previous_target[3] = 3.1
        previous_target[5] = -4.2
        planner.reset(robot.fk(previous_target), previous_target)
        result = fine.plan(j6_intent, measured, q, .02)
        self.assertFalse(result.accepted)
        self.assertEqual(result.status, 'orientation_lead_limit')

    def test_valid_opt_in_accepts_exact_rates_without_mutating_config(self):
        config = full_profile()
        before = deepcopy(config)
        self.assertIs(validate_config(config, motion=True), config)
        self.assertEqual(config, before)
        for key, cap in FULL_RATES.items():
            with self.subTest(key=key):
                candidate = full_profile()
                candidate['safety'][key] = cap + .000001
                with self.assertRaisesRegex(ValueError, key):
                    validate_config(candidate, motion=True)

    def test_full_mode_requires_each_feature_and_stop_gate(self):
        cases = [('control', 'trial_mode', False),
                 ('control', 'one_shot_free_workspace', False),
                 ('control', 'backend', 'pose'),
                 ('control', 'arm_enabled', False),
                 ('control', 'gripper_enabled', False),
                 ('control', 'verify_grip_stop', False),
                 ('robot', 'stop_mode', 'slow'),
                 ('robot', 'stop_hold_current_joint', True),
                 ('safety', 'joint_limit_margin_deg', 9.9),
                 ('safety', 'stop_confirmation_timeout_s', 1.9)]
        for section, key, value in cases:
            with self.subTest(key=key):
                config = full_profile()
                config[section][key] = value
                with self.assertRaisesRegex(ValueError, 'full_function_trial'):
                    validate_config(config, motion=True)
        for section, key in (('control', 'fine'), ('recording', 'episodes')):
            for value in ({}, {'enabled': False}, None):
                with self.subTest(key=key, value=value):
                    config = full_profile()
                    config[section][key] = value
                    with self.assertRaisesRegex(ValueError, 'full_function_trial'):
                        validate_config(config, motion=True)

    def test_direction_confirmation_is_required_for_live_fine_motion(self):
        config = full_profile()
        config['control']['fine']['axes_confirmed'] = False
        validate_config(config)
        with self.assertRaisesRegex(ValueError, 'fine.axes_confirmed'):
            validate_config(config, motion=True)
        config = full_profile()
        config['safety']['emergency_stop_confirmed'] = False
        with self.assertRaisesRegex(ValueError, 'emergency_stop_confirmed'):
            validate_config(config, motion=True)

    def test_staged_speedup_cannot_be_combined_with_full_function_mode(self):
        config = full_profile()
        config['control'].update(one_shot_speedup_trial=True, verify_stop_before_speedup=True)
        with self.assertRaisesRegex(ValueError, '不能同时启用'):
            validate_config(config, motion=True)

    def test_full_flag_is_strict_boolean_even_without_live_motion(self):
        for value in (None, 0, 1, 'true', [], {}):
            with self.subTest(value=value):
                config = full_profile()
                config['control']['full_function_trial'] = value
                with self.assertRaisesRegex(ValueError, 'control.full_function_trial 必须为布尔值'):
                    validate_config(config)

    def test_unlimited_requires_explicit_null_and_valid_opt_in(self):
        for value in (60, 61, 0, False, 'null', 'missing'):
            with self.subTest(value=value):
                config = full_profile()
                if value == 'missing':
                    config['control'].pop('motion_budget_s')
                else:
                    config['control']['motion_budget_s'] = value
                with self.assertRaisesRegex(ValueError, 'motion_budget_s'):
                    validate_config(config, motion=True)
        for full_flag in (False, 'missing'):
            with self.subTest(full_flag=full_flag):
                config = full_profile()
                if full_flag == 'missing':
                    config['control'].pop('full_function_trial')
                else:
                    config['control']['full_function_trial'] = False
                with self.assertRaisesRegex(ValueError, 'unlimited_motion_budget'):
                    validate_config(config, motion=True)
        config = full_profile()
        config['control']['unlimited_motion_budget'] = False
        with self.assertRaisesRegex(ValueError, 'motion_budget_s'):
            validate_config(config, motion=True)

    def test_full_flag_does_not_implicitly_remove_duration_budget(self):
        config = full_profile()
        config['control'].update(unlimited_motion_budget=False, motion_budget_s=60)
        validate_config(config, motion=True)
        config['control']['motion_budget_s'] = 60.000001
        with self.assertRaisesRegex(ValueError, '60 秒'):
            validate_config(config, motion=True)

    def test_missing_or_false_full_flag_preserves_all_ordinary_trial_caps(self):
        for flag in (False, 'missing'):
            for key, cap in NORMAL_RATES.items():
                with self.subTest(flag=flag, key=key):
                    config = full_profile()
                    config['control'].update(unlimited_motion_budget=False, motion_budget_s=60)
                    if flag == 'missing':
                        config['control'].pop('full_function_trial')
                    else:
                        config['control']['full_function_trial'] = False
                    config['safety'].update(NORMAL_RATES)
                    validate_config(config, motion=True)
                    config['safety'][key] = cap + .000001
                    with self.assertRaisesRegex(ValueError, key):
                        validate_config(config, motion=True)

    def test_unlimited_fine_planner_retains_joint_margin_and_tracking_guard(self):
        config = full_profile()
        robot = SimulatedRobot()
        q = np.array([0., 0., 0., 0., 0., 160.])
        planner = ReachabilityPlanner(robot.solve_ik, robot.lower_deg, robot.upper_deg,
            dict(config['safety'], control_rate_hz=50), enforce_feedback_lead=True)
        planner.reset(robot.fk(q), q)
        fine = FinePlanner(planner, robot.fk, linear_speed_m_s=.01, j6_speed_deg_s=6.)
        limited = fine.plan(FineIntent('right_x', -1.), robot.fk(q), q, .02)
        self.assertFalse(limited.accepted)
        self.assertEqual(limited.status, 'joint_limit')
        np.testing.assert_array_equal(planner.last_joint_deg, q)
        q = np.zeros(6)
        planner.reset(robot.fk(q), q)
        displaced = q.copy()
        displaced[5] = config['safety']['max_joint_tracking_error_deg'] + .1
        tracked = fine.plan(FineIntent('right_x', -1.), robot.fk(displaced), displaced, .02)
        self.assertFalse(tracked.accepted)
        self.assertEqual(tracked.status, 'joint_tracking_error')
        np.testing.assert_array_equal(planner.last_joint_deg, q)


class VirtualClock:
    def __init__(self):
        self.now = 100.

    def monotonic(self):
        return self.now

    def monotonic_ns(self):
        return round(self.now * 1e9)

    def sleep(self, seconds):
        self.now += max(0., seconds)


class FullLoopRobot(SimulatedRobot):
    resume_arm_motion = hardware.RealManBackend.resume_arm_motion

    def __init__(self, clock, config):
        super().__init__()
        self.clock, self.config = clock, config
        self.connected = False
        self._arm_stop_latched = False
        self.last_stop_report = None
        self.stop_confirmation_timeout_s = 2.
        self.sent_times = []

    def connect(self):
        self.connected = True
        return super().connect()

    def _require_motion(self):
        if not self.connected or not self.motion_enabled:
            raise PermissionError('Synthetic actuator is not enabled')

    def read(self, now_ns=None):
        return super().read(self.clock.monotonic_ns())

    def send_joint(self, joints):
        if self._arm_stop_latched:
            raise AssertionError('A joint target passed the stop latch')
        self.sent_times.append(self.clock.monotonic_ns())
        super().send_joint(joints)

    def stop(self):
        self._require_motion()
        self._arm_stop_latched = True
        super().stop()
        now = self.clock.monotonic_ns()
        self.last_stop_report = dict(type='stop_without_target', stop_mode='quick',
            stop_started_ns=now, stop_sdk_returned_ns=now, stop_sdk_return_code=0,
            hold_attempted=False, hold_succeeded=False, error=None)
        return self.last_stop_report

    def stop_all(self):
        return self.stop()


class FullLoopSource:
    def __init__(self, clock, *, invalid_at=None, release_at=None):
        self.clock, self.invalid_at, self.release_at = clock, invalid_at, release_at
        self.i = 0
        self.closed = False

    def connect(self):
        pass

    def read(self):
        self.i += 1
        grip = self.i >= 4 and (self.release_at is None or self.i < self.release_at)
        return SimpleNamespace(timestamp_ns=self.i * 20_000_000,
            right_pose=np.array([.2, .5, -.3, 0., 0., 0., 1.]),
            right_grip=float(grip), right_trigger=0., right_a=False, right_b=False)

    def read_motion_controls(self):
        # A small deflection keeps this long synthetic trial away from limits.
        return dict(valid=self.invalid_at is None or self.i < self.invalid_at,
            timestamp_ns=self.i * 20_000_000, pc_read_ns=self.clock.monotonic_ns(),
            right_axis=(.2 if self.i >= 5 else 0., 0.), left_axis=(0., 0.), left_y=self.i == 3)

    def read_left_controls(self):
        return dict(valid=True, timestamp_ns=self.i * 20_000_000,
            pc_read_ns=self.clock.monotonic_ns(), left_x=False, left_y=False,
            left_trigger=0., left_grip=0.)

    def close(self):
        self.closed = True


class FullFunctionRuntimeTests(unittest.TestCase):
    def exercise(self, *, seconds, invalid_at=None, release_at=None):
        config = full_profile()
        clock = VirtualClock()
        robot = FullLoopRobot(clock, config['robot'])
        source = FullLoopSource(clock, invalid_at=invalid_at, release_at=release_at)
        worker = MagicMock()
        worker.start.return_value = {'simulation': True}
        worker.poll.return_value = worker.close.return_value = []
        episodes = MagicMock()
        episodes.status = {'state': 'IDLE', 'mode': 'rgb'}
        with tempfile.TemporaryDirectory() as directory:
            config['recording']['root'] = directory
            config['_config_path'] = str(Path(directory) / 'one-shot.yaml')
            with patch.object(hardware, 'RealManBackend', return_value=robot), \
                 patch.object(hardware, 'XrSource', return_value=source), \
                 patch('teleop_toolkit.runtime.GripperWorker', return_value=worker), \
                 patch('teleop_toolkit.episode_recording.EpisodeRecorder', return_value=episodes), \
                 patch('builtins.input', return_value='OK'), \
                 patch('sys.stdout', new_callable=io.StringIO) as output, \
                 patch('teleop_toolkit.runtime.time.monotonic', side_effect=clock.monotonic), \
                 patch('teleop_toolkit.runtime.time.monotonic_ns', side_effect=clock.monotonic_ns), \
                 patch('teleop_toolkit.runtime.time.sleep', side_effect=clock.sleep):
                result = run_live(config, enable_motion=True, seconds=seconds)
            path = next(Path(directory).glob('session-*'))
            metadata = json.loads((path / 'session.json').read_text())
            rows = [json.loads(x) for x in (path / 'states.jsonl').read_text().splitlines()]
            events = [json.loads(x) for x in (path / 'events.jsonl').read_text().splitlines()]
            consumed = json.loads(Path(config['_config_path'] + '.consumed.json').read_text())
        self.assertEqual(result['result'], 'duration_limit', output.getvalue())
        self.assertIsNone(metadata['error'], output.getvalue())
        self.assertTrue(robot.closed and source.closed)
        self.assertEqual(consumed['phase'], 'finished')
        self.assertTrue(consumed['normal_config_unchanged'])
        return SimpleNamespace(result=result, metadata=metadata, rows=rows, events=events,
                               robot=robot, source=source, worker=worker, episodes=episodes)

    def test_unlimited_fine_sends_beyond_sixty_seconds_then_input_loss_stops(self):
        trial = self.exercise(seconds=63., invalid_at=3100)
        self.assertIsNone(trial.metadata['motion_budget_s'])
        self.assertTrue(trial.metadata['motion_budget_unlimited'])
        self.assertFalse(trial.metadata['motion_budget_exhausted'])
        self.assertIsNone(trial.metadata['motion_budget_deadline_ns'])
        self.assertFalse(any(x['event'].startswith('motion_budget_') for x in trial.events))
        self.assertTrue(trial.robot.sent_times)
        self.assertGreater(trial.robot.sent_times[-1] - trial.robot.sent_times[0], 60_000_000_000)
        invalid = [x for x in trial.rows if x['status'] == 'fine_input_unavailable']
        self.assertTrue(invalid)
        self.assertTrue(all(t < invalid[0]['pc_monotonic_ns'] for t in trial.robot.sent_times))
        self.assertTrue(any(x['event'] == 'stop_confirmed' for x in trial.events))
        self.assertFalse(any(x['event'] in ('fault', 'stop_unconfirmed') for x in trial.events))
        trial.worker.submit.assert_not_called()
        self.assertTrue(trial.episodes.observe.called)

    def test_unlimited_fine_still_stops_on_grip_release_without_reengaging(self):
        trial = self.exercise(seconds=1.5, release_at=20)
        releases = [x for x in trial.events if x['event'] == 'grip_release_observed']
        self.assertEqual(len(releases), 1)
        self.assertGreater(len(trial.robot.sent_times), 0)
        self.assertTrue(all(t < releases[0]['pc_monotonic_ns'] for t in trial.robot.sent_times))
        confirmed = [x for x in trial.events if x['event'] == 'stop_confirmed']
        self.assertGreaterEqual(len(confirmed), 1)
        self.assertLessEqual(confirmed[0]['pc_monotonic_ns'] - releases[0]['pc_monotonic_ns'], 2_000_000_000)
        self.assertFalse(any(x['event'] in ('fault', 'stop_unconfirmed') for x in trial.events))
        self.assertFalse(trial.metadata['motion_budget_exhausted'])


if __name__ == '__main__':
    unittest.main()
