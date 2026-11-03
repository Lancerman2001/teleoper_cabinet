"""Double-rate caps require single-use authority and an explicit stop gate."""
from copy import deepcopy
import unittest

from teleop_toolkit.config import load_config, validate_config


RATES = {'max_linear_speed_m_s': .04, 'max_angular_speed_deg_s': 12,
         'max_joint_velocity_deg_s': 16, 'max_joint_step_deg': .32}


class SpeedupProfileTests(unittest.TestCase):
    def normal(self):
        config = load_config()
        config['robot']['stop_mode'] = 'quick'
        config['control'].update(trial_mode=True, scale_factor=.8,
            motion_budget_s=60, verify_grip_stop=True)
        config['safety'].update(axes_confirmed=False, emergency_stop_confirmed=True,
            intent_policy='bounded', command_workspace_margin_m=0,
            max_linear_speed_m_s=.02, max_angular_speed_deg_s=6,
            max_joint_velocity_deg_s=8, max_joint_step_deg=.16,
            workspace={axis: {'min': -.05, 'max': .05} for axis in 'xyz'})
        return config

    def one_shot(self):
        config = self.normal()
        config['control'].update(one_shot_free_workspace=True, scale_factor=1.0,
            one_shot_restore_config=config['_config_path'])
        config['safety']['workspace'] = {
            axis: {'min': None, 'max': None} for axis in 'xyz'}
        return config

    def fast(self):
        config = self.one_shot()
        config['control'].update(one_shot_speedup_trial=True, verify_stop_before_speedup=True)
        config['robot']['stop_hold_current_joint'] = False
        config['safety'].update(RATES)
        return config

    def test_complete_speedup_profile_allows_exact_double_caps_without_mutation(self):
        config = self.fast()
        before = deepcopy(config)
        self.assertIs(validate_config(config, motion=True), config)
        self.assertEqual(config, before)
        self.assertFalse(config['safety']['axes_confirmed'])
        self.assertEqual(config['control']['scale_factor'], 1)
        self.assertEqual(config['control']['motion_budget_s'], 60)

    def test_unlimited_duration_is_single_shot_and_requires_two_second_stop_and_joint_margin(self):
        config = self.fast()
        config['control'].update(unlimited_motion_budget=True, motion_budget_s=None)
        config['safety'].update(stop_confirmation_timeout_s=2.0, joint_limit_margin_deg=10)
        validate_config(config, motion=True)
        for change in (
                lambda c: c['control'].update(motion_budget_s=60),
                lambda c: c['safety'].update(stop_confirmation_timeout_s=1.9),
                lambda c: c['safety'].update(joint_limit_margin_deg=9.9),
                lambda c: c['control'].update(one_shot_speedup_trial=False),
                lambda c: c['control'].pop('motion_budget_s')):
            candidate = self.fast()
            candidate['control'].update(unlimited_motion_budget=True, motion_budget_s=None)
            candidate['safety'].update(stop_confirmation_timeout_s=2.0, joint_limit_margin_deg=10)
            change(candidate)
            with self.assertRaises(ValueError):
                validate_config(candidate, motion=True)

    def test_double_caps_cannot_be_exceeded(self):
        for key, maximum in RATES.items():
            with self.subTest(key=key):
                config = self.fast()
                config['safety'][key] = maximum + .000001
                with self.assertRaisesRegex(ValueError, key):
                    validate_config(config, motion=True)

    def test_false_or_missing_speedup_keeps_old_one_shot_and_normal_caps(self):
        for builder in (self.normal, self.one_shot):
            for flag in ('missing', False):
                for key, value in RATES.items():
                    with self.subTest(profile=builder.__name__, flag=flag, key=key):
                        config = builder()
                        if flag is False:
                            config['control']['one_shot_speedup_trial'] = False
                        config['safety'][key] = value
                        with self.assertRaisesRegex(ValueError, key):
                            validate_config(config, motion=True)
                validate_config(builder(), motion=True)

    def test_speedup_requires_all_stop_and_single_use_prerequisites(self):
        cases = [('control', 'one_shot_free_workspace', False),
                 ('control', 'trial_mode', False),
                 ('control', 'backend', 'pose'),
                 ('control', 'arm_enabled', False),
                 ('control', 'verify_grip_stop', False),
                 ('control', 'verify_stop_before_speedup', False),
                 ('robot', 'stop_hold_current_joint', True),
                 ('robot', 'stop_mode', 'slow')]
        for section, key, value in cases:
            with self.subTest(key=key):
                config = self.fast()
                config[section][key] = value
                with self.assertRaises(ValueError):
                    validate_config(config, motion=True)
        for section, key in [('control', 'one_shot_free_workspace'),
                ('control', 'verify_grip_stop'),
                ('control', 'verify_stop_before_speedup')]:
            with self.subTest(missing=key):
                config = self.fast()
                config[section].pop(key)
                with self.assertRaises(ValueError):
                    validate_config(config, motion=True)

    def test_new_switches_are_strict_booleans_even_without_active_speedup(self):
        for section, key in [('control', 'one_shot_speedup_trial'),
                ('control', 'verify_stop_before_speedup'),
                ('robot', 'stop_hold_current_joint')]:
            for value in (None, 0, 1, 'true', [], {}):
                with self.subTest(key=key, value=value):
                    config = self.normal()
                    config[section][key] = value
                    with self.assertRaisesRegex(ValueError, key):
                        validate_config(config, motion=True)

    def test_retired_hold_policy_is_rejected_even_with_other_stop_guards(self):
        for builder in (self.normal, self.fast):
            config = builder()
            config['robot']['stop_hold_current_joint'] = True
            with self.assertRaisesRegex(ValueError, 'stop_hold_current_joint.*已停用'):
                validate_config(config, motion=True)

    def test_speedup_omitted_hold_flag_is_false_and_does_not_weaken_stop_gate(self):
        config = self.fast()
        config['robot'].pop('stop_hold_current_joint')
        validate_config(config, motion=True)
        config['control']['verify_grip_stop'] = False
        with self.assertRaises(ValueError):
            validate_config(config, motion=True)

    def test_stop_before_speedup_flag_alone_does_not_raise_any_cap(self):
        config = self.one_shot()
        config['control']['verify_stop_before_speedup'] = True
        validate_config(config, motion=True)
        config['safety']['max_joint_velocity_deg_s'] = 16
        with self.assertRaisesRegex(ValueError, 'max_joint_velocity_deg_s'):
            validate_config(config, motion=True)

    def test_speedup_does_not_raise_gain_budget_or_remove_existing_gates(self):
        for section, key, value in [('control', 'scale_factor', 1.000001),
                ('control', 'motion_budget_s', 60.000001),
                ('safety', 'emergency_stop_confirmed', False),
                ('safety', 'intent_policy', 'hold'),
                ('safety', 'command_workspace_margin_m', .002)]:
            with self.subTest(key=key):
                config = self.fast()
                config[section][key] = value
                with self.assertRaises(ValueError):
                    validate_config(config, motion=True)
        config = self.fast()
        config['safety']['workspace']['x'] = {'min': -.05, 'max': .05}
        with self.assertRaisesRegex(ValueError, 'workspace.x'):
            validate_config(config, motion=True)

    def test_creating_temporary_speedup_profile_does_not_edit_normal_parameters(self):
        normal = self.normal()
        before = deepcopy(normal)
        temporary = deepcopy(normal)
        temporary['robot']['stop_hold_current_joint'] = False
        temporary['control'].update(one_shot_free_workspace=True, one_shot_speedup_trial=True,
            verify_stop_before_speedup=True, one_shot_restore_config=normal['_config_path'],
            scale_factor=1)
        temporary['safety'].update(RATES)
        temporary['safety']['workspace'] = {
            axis: {'min': None, 'max': None} for axis in 'xyz'}
        validate_config(temporary, motion=True)
        self.assertEqual(normal, before)
        self.assertNotIn('one_shot_speedup_trial', normal['control'])
        self.assertNotIn('verify_stop_before_speedup', normal['control'])
        self.assertEqual(normal['control']['scale_factor'], .8)
        self.assertEqual(normal['safety']['max_joint_velocity_deg_s'], 8)


if __name__ == '__main__':
    unittest.main()
