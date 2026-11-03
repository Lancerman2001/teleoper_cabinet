"""Full-function fine tuning and measured-pose direction regression, no IO."""
from copy import deepcopy
from pathlib import Path
import unittest

import numpy as np

from teleop_toolkit.config import load_config, validate_config
from teleop_toolkit.fine_control import select_stick_axes, velocity_command
from teleop_toolkit.math3d import Pose, euler_to_quat, quat_to_matrix
from test_full_function_limits import full_profile


def faster_profile():
    config = full_profile()
    config['control']['fine'].update(linear_speed_m_s=.04, j6_speed_deg_s=24.,
        max_linear_speed_m_s=.04, max_angular_speed_deg_s=24.,
        max_joint_velocity_deg_s=24., max_joint_step_deg=.48, axis_signs={'left_x': -1})
    return config


class FineSpeedProfileTests(unittest.TestCase):
    def test_full_function_accepts_doubled_fine_rates_with_coarse_nine(self):
        config = faster_profile()
        validate_config(config, motion=True)
        self.assertEqual(config['safety']['max_angular_speed_deg_s'], 9.)
        for key, limit in (('linear_speed_m_s', .04), ('j6_speed_deg_s', 24.),
                           ('max_linear_speed_m_s', .04), ('max_angular_speed_deg_s', 24.),
                           ('max_joint_velocity_deg_s', 24.), ('max_joint_step_deg', .48)):
            for value in (limit + 1e-6, float('inf'), float('nan'), True, None, '24', 0., -1.):
                with self.subTest(key=key, value=value):
                    candidate = deepcopy(config)
                    candidate['control']['fine'][key] = value
                    with self.assertRaisesRegex(ValueError, key):
                        validate_config(candidate, motion=True)

    def test_ordinary_fine_cannot_use_full_function_rates_or_override(self):
        for key, value in (('linear_speed_m_s', .02), ('j6_speed_deg_s', 12.),
                           ('max_linear_speed_m_s', .04), ('max_angular_speed_deg_s', 24.),
                           ('max_joint_velocity_deg_s', 24.), ('max_joint_step_deg', .48)):
            config = full_profile()
            config['control'].update(full_function_trial=False,
                unlimited_motion_budget=False, motion_budget_s=60)
            config['control']['fine'][key] = value
            with self.subTest(key=key), self.assertRaisesRegex(ValueError, key):
                validate_config(config)

    def test_live_template_matches_new_tuning_and_retains_stop_guards(self):
        path = Path(__file__).resolve().parents[1] / 'config.full-function.template.yaml'
        config = load_config(path)
        # Published templates must require the new site's own confirmation.
        self.assertFalse(config['safety']['axes_confirmed'])
        self.assertFalse(config['safety']['emergency_stop_confirmed'])
        self.assertFalse(config['control']['fine']['axes_confirmed'])
        with self.assertRaises(ValueError):
            validate_config(config, motion=True)
        config = deepcopy(config)
        config['safety']['axes_confirmed'] = True
        config['safety']['emergency_stop_confirmed'] = True
        config['control']['fine']['axes_confirmed'] = True
        validate_config(config, motion=True)
        fine = config['control']['fine']
        self.assertEqual(fine['linear_speed_m_s'], .03)
        self.assertEqual(fine['j6_speed_deg_s'], 9.)
        for key in ('max_linear_speed_m_s', 'max_angular_speed_deg_s',
                    'max_joint_velocity_deg_s', 'max_joint_step_deg'):
            self.assertEqual(fine[key], config['safety'][key])
        self.assertEqual(fine['axis_signs'], dict(right_x=1, right_y=1, left_x=-1, left_y=1))
        self.assertEqual(config['safety']['max_angular_speed_deg_s'], 9.)
        self.assertEqual(config['safety']['max_joint_velocity_deg_s'], 12.)
        self.assertEqual(config['safety']['max_joint_step_deg'], .24)
        self.assertEqual(config['safety']['stop_confirmation_timeout_s'], 2.)
        self.assertEqual(config['safety']['joint_limit_margin_deg'], 10.)
        self.assertEqual(config['control']['unlimited_motion_budget'], True)
        self.assertIsNone(config['control']['motion_budget_s'])

    def test_only_tool_y_is_reversed_including_rotated_tool_pose(self):
        for euler in ([0., 0., 0.], [.4, -.7, 1.1]):
            pose = Pose(np.zeros(3), euler_to_quat(euler))
            for axis, right, left in (
                    ('right_x', (1., 0.), (0., 0.)),
                    ('right_y', (0., 1.), (0., 0.)),
                    ('left_x', (0., 0.), (1., .2)),
                    ('left_y', (0., 0.), (0., 1.))):
                before = select_stick_axes(right, left)
                after = select_stick_axes(right, left, axis_signs={'left_x': -1})
                old_v, old_w = velocity_command(before, pose, linear_speed_m_s=.02,
                                                j6_speed_deg_s=12.)
                new_v, new_w = velocity_command(after, pose, linear_speed_m_s=.02,
                                                j6_speed_deg_s=12.)
                with self.subTest(euler=euler, axis=axis):
                    self.assertEqual(tuple(i.axis for i in before), tuple(i.axis for i in after))
                    np.testing.assert_allclose(new_v, -old_v if axis == 'left_x' else old_v)
                    self.assertEqual(new_w, old_w)
                    if axis == 'left_x':
                        np.testing.assert_allclose(new_v, .02 * quat_to_matrix(pose.quaternion)[:, 1])


if __name__ == '__main__':
    unittest.main()
