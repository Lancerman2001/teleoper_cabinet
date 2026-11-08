"""Unlimited duration changes no startup, stop or freshness admission rules."""
from copy import deepcopy
from pathlib import Path
import unittest
from unittest.mock import patch

from teleop_toolkit.config import load_config, validate_config
import test_speed_experiment_runtime as runtime_tests
from test_speed_experiment import experiment_profile


class LateMotionSource(runtime_tests.ExperimentSource):
    def read(self):
        frame = super().read()
        frame.right_grip = float(5 <= self.i < 10 or 30 <= self.i < 40 or 3100 <= self.i < 3150)
        frame.right_trigger = float(self.i == 3)
        return frame

    def read_motion_controls(self):
        sample = super().read_motion_controls()
        sample['left_y'] = self.i in (4, 28)
        if self.i >= 3100:
            sample['right_axis'] = (0., .4 if 3101 <= self.i < 3150 else 0.)
        return sample


class UnlimitedProfileTests(unittest.TestCase):
    def config(self):
        config = experiment_profile()
        config['control'].update(unlimited_motion_budget=True, motion_budget_s=None)
        return config

    def test_explicit_unlimited_profile_is_valid_without_mutation(self):
        config = self.config()
        before = deepcopy(config)
        validate_config(config, motion=True)
        self.assertEqual(config, before)

    def test_unlimited_requires_null_and_both_explicit_settings(self):
        for unlimited, budget in ((True, 60), (False, None), (1, None), ('true', None)):
            config = self.config()
            config['control'].update(unlimited_motion_budget=unlimited, motion_budget_s=budget)
            with self.subTest(unlimited=unlimited, budget=budget), self.assertRaises(ValueError):
                validate_config(config, motion=True)
        config = self.config()
        del config['control']['motion_budget_s']
        with self.assertRaises(ValueError):
            validate_config(config, motion=True)

    def test_unlimited_does_not_bypass_startup_stop_or_other_guards(self):
        for section, key, value in (
                ('control', 'verify_stop_before_speedup', False),
                ('control', 'verify_grip_stop', False), ('control', 'full_function_trial', False),
                ('robot', 'stop_mode', 'slow'), ('safety', 'emergency_stop_confirmed', False),
                ('safety', 'stop_confirmation_timeout_s', 3.),
                ('safety', 'joint_limit_margin_deg', 0.)):
            config = self.config()
            config[section][key] = value
            with self.subTest(key=key), self.assertRaises(ValueError):
                validate_config(config, motion=True)

    def test_named_profiles_only_differ_in_duration(self):
        root = Path(__file__).resolve().parents[1]
        unlimited = load_config(root / 'config.full-function.unlimited.yaml')
        timed = load_config(root / 'config.full-function.60s.yaml')
        unlimited.pop('_config_path'); timed.pop('_config_path')
        timed['control'].update(unlimited_motion_budget=True, motion_budget_s=None)
        self.assertEqual(unlimited, timed)

    def test_fresh_motion_can_reengage_after_sixty_seconds(self):
        with patch('test_speed_experiment_runtime.ExperimentSource', LateMotionSource):
            trial = runtime_tests.SpeedExperimentRuntimeTests().exercise(unlimited=True, seconds=64.)
        self.assertIsNone(trial.error, trial.console)
        self.assertTrue(trial.metadata['motion_budget_unlimited'])
        self.assertIsNone(trial.metadata['motion_budget_deadline_ns'])
        self.assertFalse(trial.metadata['motion_budget_exhausted'])
        self.assertGreater(trial.robot.sent_times[-1] - trial.robot.sent_times[0], 60_000_000_000)
        self.assertFalse(any(e['event'].startswith('motion_budget_') for e in trial.events))
        self.assertTrue(any(e['event'] == 'speedup_stop_check_passed' for e in trial.events))

    def test_failed_startup_stop_still_blocks_unlimited_profile(self):
        trial = runtime_tests.SpeedExperimentRuntimeTests().exercise(unlimited=True, slow_stop=True)
        self.assertIn('Speed experiment stop check failed', trial.error or '')
        self.assertFalse(any(e['event'] == 'speedup_rates_enabled' for e in trial.events))


if __name__ == '__main__':
    unittest.main()
