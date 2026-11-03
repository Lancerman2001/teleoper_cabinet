from copy import deepcopy
import unittest

from teleop_toolkit.config import load_config, validate_config


class FineConfigTests(unittest.TestCase):
    def config(self):
        c = deepcopy(load_config())
        c['safety']['axes_confirmed'] = c['safety']['emergency_stop_confirmed'] = True
        c['safety']['workspace'] = {axis: {'min': -1., 'max': 1.} for axis in 'xyz'}
        c['control']['fine'] = dict(enabled=True, axes_confirmed=True)
        return c

    def test_enabled_fine_is_valid_after_axes_verified(self):
        validate_config(self.config(), motion=True)

    def test_unverified_axes_allow_read_only_but_block_motion(self):
        c = self.config()
        c['control']['fine']['axes_confirmed'] = False
        validate_config(c)
        with self.assertRaisesRegex(ValueError, 'axes_confirmed'):
            validate_config(c, motion=True)

    def test_joint_backend_and_arm_are_required(self):
        for changes in ({'backend': 'pose'}, {'arm_enabled': False}):
            c = self.config()
            c['control'].update(changes)
            with self.assertRaisesRegex(ValueError, 'joint'):
                validate_config(c)

    def test_bad_parameters_are_rejected(self):
        for key, value in (('enabled', 1), ('axes_confirmed', 1), ('deadzone', 1.),
                           ('deadzone', float('nan')), ('response_exponent', 0),
                           ('linear_speed_m_s', .5), ('j6_speed_deg_s', 30),
                           ('axis_signs', {'right_x': 0}), ('axis_signs', {'left_x': True}),
                           ('axis_signs', {'other': 1})):
            with self.subTest(key=key, value=value):
                c = self.config()
                c['control']['fine'][key] = value
                with self.assertRaises(ValueError):
                    validate_config(c)

    def test_sign_overrides_are_valid(self):
        c = self.config()
        c['control']['fine']['axis_signs'] = dict(right_x=-1, right_y=1, left_x=-1, left_y=1)
        validate_config(c, motion=True)

    def test_missing_fine_keeps_legacy_profiles_valid(self):
        c = self.config()
        del c['control']['fine']
        validate_config(c, motion=True)


if __name__ == '__main__':
    unittest.main()
