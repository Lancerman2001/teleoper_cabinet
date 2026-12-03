"""Direct startup uses normal rates while retaining monitored Grip stopping.

Only synthetic controllers, robot feedback and a virtual clock are used.
"""
from contextlib import redirect_stdout
import io
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

import numpy as np
import yaml

from published_profile import simulated_full_profile
from teleop_toolkit.config import load_config
from teleop_toolkit.trial_launcher import main as launch
import test_speed_experiment_runtime as runtime_tests


class DirectCoarseSource(runtime_tests.ExperimentSource):
    def read(self):
        frame = super().read()
        frame.right_grip = float(5 <= self.i < 21)
        frame.right_trigger = float(self.i == 3)
        frame.right_pose[0] = .2 + max(0, min(self.i, 20)-5) * .01
        return frame

    def read_motion_controls(self):
        sample = super().read_motion_controls()
        sample.update(right_axis=(0., 0.), left_axis=(0., 0.), left_y=False)
        return sample


class DirectFineSource(DirectCoarseSource):
    def read_motion_controls(self):
        sample = super().read_motion_controls()
        sample.update(left_y=self.i == 4,
                      right_axis=(float(6 <= self.i < 21), 0.))
        return sample


class DirectStartupTests(unittest.TestCase):
    def exercise(self, source=DirectCoarseSource, **kwargs):
        profile = simulated_full_profile()
        with patch('test_speed_experiment_runtime.ExperimentSource', source):
            return runtime_tests.SpeedExperimentRuntimeTests().exercise(
                profile=profile, startup_check=False, unlimited=True, **kwargs)

    def assert_no_startup_gate(self, trial):
        self.assertFalse(trial.metadata['speedup_requires_observed_grip_stop'])
        self.assertIsNone(trial.metadata['speedup_stop_max_elapsed_ms'])
        self.assertTrue(trial.metadata['verify_grip_stop'])
        self.assertFalse(any(e['event'].startswith('speedup_') for e in trial.events))
        self.assertFalse(any(r.get('speedup_stage') == 'verify_grip_stop' for r in trial.rows))
        self.assertIn('启动试停已取消', trial.console)

    def test_first_coarse_segment_uses_normal_rates_and_exceeds_ten_mm(self):
        trial = self.exercise()
        self.assertEqual(trial.metadata['task_name'], 'default')
        self.assertIsNone(trial.error, trial.console)
        self.assert_no_startup_gate(trial)
        commands = [e for e in trial.events if e['event'] == 'arm_command']
        stops = [e for e in trial.events if e['event'] == 'stop_requested']
        self.assertGreater(len(commands), 5)
        self.assertLess(commands[0]['pc_monotonic_ns'], stops[0]['pc_monotonic_ns'])
        reference = next(r['control_feedback_pose']['position_m'] for r in trial.rows
                         if r['status'] == 'clutch_reference')
        positions = [np.array(c['pose']['position_m']) for c in commands]
        self.assertGreater(max(np.linalg.norm(p-reference) for p in positions), .01)
        steps = [np.linalg.norm(b-a) for a, b in zip(positions, positions[1:])]
        self.assertGreater(max(steps), .0004 + 1e-9)
        self.assertLessEqual(max(steps), .0012 + 1e-9)
        self.assertFalse(any(t > stops[0]['pc_monotonic_ns'] for t in trial.robot.sent_times))

    def test_fine_mode_uses_configured_j6_rate_before_any_startup_stop(self):
        trial = self.exercise(DirectFineSource)
        self.assertIsNone(trial.error, trial.console)
        self.assert_no_startup_gate(trial)
        commands = [e for e in trial.events if e['event'] == 'arm_command']
        stop = next(e for e in trial.events if e['event'] == 'stop_requested')
        self.assertTrue(commands, trial.console)
        self.assertLess(commands[0]['pc_monotonic_ns'], stop['pc_monotonic_ns'])
        self.assertTrue(any(r.get('control_mode') == 'fine' for r in trial.rows))
        self.assertAlmostEqual(abs(commands[0]['joint_deg'][5]), 2.4, places=6)
        self.assertEqual(trial.metadata['gripper_tx'], 0)

    def test_normal_stop_after_one_point_five_seconds_still_confirms_within_two_point_five(self):
        trial = self.exercise(slow_stop=True, slow_stop_s=1.6, seconds=3.)
        self.assertIsNone(trial.error, trial.console)
        self.assert_no_startup_gate(trial)
        stop = next(e for e in trial.events if e['event'] == 'stop_requested')
        confirmed = next(e for e in trial.events if e['event'] == 'stop_confirmed')
        self.assertGreater(confirmed['elapsed_ms'], 1500.)
        self.assertLess(confirmed['elapsed_ms'], 2500.)
        self.assertEqual(confirmed['confirmation_timeout_ms'], 2500.)
        self.assertFalse(any(t > stop['pc_monotonic_ns'] for t in trial.robot.sent_times))

    def test_normal_stop_timeout_still_faults_without_new_targets(self):
        trial = self.exercise(slow_stop=True, slow_stop_s=2.7, seconds=3.6)
        self.assertIn('Arm stop not confirmed: timeout', trial.error or '', trial.console)
        self.assert_no_startup_gate(trial)
        failure = next(e for e in trial.events if e['event'] == 'stop_unconfirmed')
        self.assertGreaterEqual(failure['elapsed_ms'], 2500.)
        self.assertEqual(failure['confirmation_timeout_ms'], 2500.)
        stop = next(e for e in trial.events if e['event'] == 'stop_requested')
        self.assertFalse(any(t > stop['pc_monotonic_ns'] for t in trial.robot.sent_times))

    def test_all_full_function_entries_prepare_without_startup_admission(self):
        root = Path(__file__).resolve().parents[1]
        for name in ('config.full-function.template.yaml',
                     'config.full-function.unlimited.yaml', 'config.full-function.60s.yaml'):
            with self.subTest(template=name), tempfile.TemporaryDirectory() as temporary:
                config = load_config(root / name)
                config.pop('_config_path', None)
                config['safety'].update(axes_confirmed=True, emergency_stop_confirmed=True)
                config['control']['fine']['axes_confirmed'] = True
                config['control']['one_shot_restore_config'] = str(root / 'config.normal-restore.yaml')
                template = Path(temporary) / name
                template.write_text(yaml.safe_dump(config, allow_unicode=True), encoding='utf-8')
                output = io.StringIO()
                with patch('builtins.input') as confirmation, \
                     patch('teleop_toolkit.cli.main') as live, redirect_stdout(output):
                    result = launch(['--template', str(template),
                                     '--output-dir', temporary, '--prepare-only'])
                self.assertEqual(result, 0, output.getvalue())
                confirmation.assert_not_called()
                live.assert_not_called()
                generated, = Path(temporary).glob('config.full-function-run-*.yaml')
                config = load_config(generated)
                self.assertIs(config['control']['verify_stop_before_speedup'], False)
                self.assertIs(config['control']['verify_grip_stop'], True)
                self.assertEqual(config['safety']['stop_confirmation_timeout_s'], 2.5)
                self.assertEqual(config['control']['initial_position']['joint_deg'], [99, 8, -153, 3, 58, 0])
                self.assertTrue(config['control']['initial_position']['enabled'])
                self.assertIs(config['control']['initial_position']['move_on_startup'], False)
                self.assertIs(config['control']['initial_position']['return_on_left_grip'], True)
                self.assertTrue(config['recording']['episodes']['prewarm'])
                self.assertEqual(config['recording']['episodes']['prewarm_s'], 2.)
                self.assertEqual(config['recording']['episodes']['mode'], 'rgbd')
                self.assertEqual(config['recording']['episodes']['camera']['fps'], 30)
                self.assertIn('从机械臂当前姿态进入遥操作待机', output.getvalue())
                self.assertNotIn('选定任务后自动MoveJ', output.getvalue())
                self.assertIn('启动试停已取消', output.getvalue())
                self.assertNotIn('须先通过本轮低速', output.getvalue())


if __name__ == '__main__':
    unittest.main()
