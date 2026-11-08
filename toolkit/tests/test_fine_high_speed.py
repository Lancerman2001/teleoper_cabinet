"""Explicit higher fine rates retain coarse, feedback and joint constraints."""
from copy import deepcopy
import unittest

import numpy as np

from teleop_toolkit.config import validate_config
from teleop_toolkit.fine_control import FineIntent, FinePlanner, select_stick_axes
from teleop_toolkit.math3d import Pose, angle_between, euler_to_quat
from teleop_toolkit.planner import ReachabilityPlanner
from teleop_toolkit.simulation import SimulatedRobot
from test_full_function_limits import full_profile


def high_speed_profile():
    config = full_profile()
    config['control']['fine'].update(high_speed=True, deadzone=.15,
        response_exponent=1., linear_speed_m_s=.06, j6_speed_deg_s=24.,
        max_linear_speed_m_s=.06, max_angular_speed_deg_s=24.,
        max_joint_velocity_deg_s=24., max_joint_step_deg=.48,
        max_position_lead_m=.005, max_orientation_lead_deg=3.)
    return config


class FineHighSpeedTests(unittest.TestCase):
    def make(self, **overrides):
        config = high_speed_profile()
        config['control']['fine'].update(overrides)
        validate_config(config, motion=True)
        robot = SimulatedRobot(motion_enabled=False)
        planner = ReachabilityPlanner(robot.solve_ik, robot.lower_deg, robot.upper_deg,
            dict(config['safety'], control_rate_hz=config['control']['rate_hz']))
        q = np.zeros(6)
        measured = robot.fk(q)
        planner.reset(measured, q)
        options = config['control']['fine']
        keys = ('linear_speed_m_s', 'j6_speed_deg_s', 'max_linear_speed_m_s',
                'max_angular_speed_deg_s', 'max_joint_velocity_deg_s',
                'max_joint_step_deg', 'max_position_lead_m', 'max_orientation_lead_deg')
        fine = FinePlanner(planner, robot.fk, **{key: options[key] for key in keys})
        return robot, planner, fine, measured, q

    def test_legacy_profiles_require_explicit_opt_in_above_forty(self):
        for flag in (None, False):
            for key in ('linear_speed_m_s', 'max_linear_speed_m_s'):
                config = high_speed_profile()
                config['control']['fine'].update(linear_speed_m_s=.04, max_linear_speed_m_s=.04)
                if flag is None:
                    del config['control']['fine']['high_speed']
                else:
                    config['control']['fine']['high_speed'] = flag
                validate_config(config, motion=True)
                config['control']['fine'][key] = .040001
                with self.subTest(flag=flag, key=key), self.assertRaisesRegex(ValueError, key):
                    validate_config(config, motion=True)

    def test_opt_in_is_strictly_boolean(self):
        for value in (0, 1, None, 'true', [], {}):
            config = high_speed_profile()
            config['control']['fine']['high_speed'] = value
            with self.subTest(value=value), self.assertRaisesRegex(ValueError, 'high_speed'):
                validate_config(config)

    def test_high_speed_requires_full_function_and_its_existing_guards(self):
        for section, key, value in (
                ('control', 'full_function_trial', False),
                ('control', 'verify_grip_stop', False),
                ('control', 'one_shot_free_workspace', False),
                ('control', 'backend', 'pose'), ('robot', 'stop_mode', 'slow'),
                ('robot', 'stop_hold_current_joint', True),
                ('safety', 'stop_confirmation_timeout_s', 3.),
                ('safety', 'joint_limit_margin_deg', 0.),
                ('safety', 'emergency_stop_confirmed', False)):
            config = high_speed_profile()
            config[section][key] = value
            with self.subTest(key=key), self.assertRaises(ValueError):
                validate_config(config, motion=True)
        config = high_speed_profile()
        config['control']['fine']['enabled'] = False
        with self.assertRaisesRegex(ValueError, 'high_speed'):
            validate_config(config)

    def test_speeds_are_still_finite_and_bounded(self):
        validate_config(high_speed_profile(), motion=True)
        for key, cap in (('linear_speed_m_s', .06), ('max_linear_speed_m_s', .06),
                         ('j6_speed_deg_s', 24.), ('max_angular_speed_deg_s', 24.),
                         ('max_joint_velocity_deg_s', 24.), ('max_joint_step_deg', .48),
                         ('max_position_lead_m', .005), ('max_orientation_lead_deg', 3.)):
            for value in (cap + 1e-6, True, None, '24', float('inf'), float('nan'), 0., -1.):
                config = high_speed_profile()
                config['control']['fine'][key] = value
                with self.subTest(key=key, value=value), self.assertRaisesRegex(ValueError, key):
                    validate_config(config)

    def test_sixty_mm_s_step_does_not_raise_coarse_limits(self):
        robot, planner, fine, measured, q = self.make()
        coarse_limits = deepcopy(planner.config)
        result = fine.plan(FineIntent('right_y', 1.), measured, q, .02)
        self.assertTrue(result.accepted)
        self.assertAlmostEqual(np.linalg.norm(result.pose.position - measured.position), .0012)
        self.assertEqual(planner.config, coarse_limits)
        self.assertEqual(planner.max_linear_speed_m_s, .04)
        planner.reset(measured, q)
        result = planner.plan(Pose(measured.position + [0., 0., .01], measured.quaternion),
                              measured, q, .02)
        self.assertTrue(result.accepted)
        self.assertAlmostEqual(np.linalg.norm(result.pose.position - measured.position), .0008)
        self.assertEqual((robot.arm_tx, robot.gripper_tx, robot.stop_count), (0, 0, 0))

    def test_j6_reaches_twenty_four_without_moving_other_joint_targets(self):
        _, planner, fine, measured, q = self.make()
        result = fine.plan(FineIntent('right_x', -1.), measured, q, .02)
        self.assertTrue(result.accepted)
        self.assertAlmostEqual(result.joint_deg[5], .48)
        np.testing.assert_array_equal(result.joint_deg[:5], q[:5])
        self.assertEqual(planner.max_joint_step_deg, .32)
        self.assertEqual(planner.max_joint_velocity_deg_s, 16.)
        planner.reset(measured, q)
        result = planner.plan(Pose(measured.position, euler_to_quat([0., 0., .1])), measured, q, .02)
        self.assertAlmostEqual(np.rad2deg(angle_between(result.pose.quaternion, measured.quaternion)),
                               .24, delta=2e-6)

    def test_two_sticks_each_select_one_axis_with_one_vector_speed_bound(self):
        _, _, fine, measured, q = self.make()
        intents = select_stick_axes((.4, 1.), (1., .4), response_exponent=1.)
        self.assertEqual([value.axis for value in intents], ['right_y', 'left_x'])
        result = fine.plan(intents, measured, q, .02)
        self.assertTrue(result.accepted)
        delta = result.pose.position - measured.position
        self.assertGreater(delta[2], 0.)
        self.assertLess(delta[1], 0.)
        self.assertAlmostEqual(np.linalg.norm(delta), .0012)

    def test_rotation_and_translation_share_one_bounded_plan(self):
        _, _, fine, measured, q = self.make()
        result = fine.plan((FineIntent('right_x', -1.), FineIntent('left_y', 1.)),
                           measured, q, .02)
        self.assertTrue(result.accepted)
        self.assertAlmostEqual(result.joint_deg[5], .48)
        self.assertAlmostEqual(np.linalg.norm(result.pose.position - measured.position), .0012)

    def test_delayed_tick_cannot_increase_a_single_step(self):
        for axis in ('right_y', 'right_x'):
            _, _, fine, measured, q = self.make()
            result = fine.plan(FineIntent(axis, 1.), measured, q, 1.)
            self.assertTrue(result.accepted)
            self.assertLessEqual(np.linalg.norm(result.pose.position - measured.position), .0012 + 1e-9)
            self.assertLessEqual(np.max(np.abs(result.joint_deg - q)), .48 + 1e-9)

    def test_lower_joint_limits_still_backtrack_higher_requested_speed(self):
        _, _, fine, measured, q = self.make(max_joint_velocity_deg_s=4., max_joint_step_deg=.08)
        result = fine.plan(FineIntent('right_x', -1.), measured, q, .02)
        self.assertTrue(result.accepted)
        self.assertLessEqual(result.joint_deg[5], .08 + 1e-9)

    def test_frozen_feedback_hits_unchanged_lead_bound_and_rejection_does_not_commit(self):
        for axis, status in (('right_y', 'position_lead_limit'),
                             ('right_x', 'orientation_lead_limit')):
            _, planner, fine, measured, q = self.make()
            for _ in range(100):
                previous = planner.last_joint_deg.copy()
                result = fine.plan(FineIntent(axis, 1.), measured, q, .02)
                if not result.accepted:
                    self.assertEqual(result.status, status)
                    np.testing.assert_array_equal(planner.last_joint_deg, previous)
                    break
                self.assertLessEqual(np.linalg.norm(result.pose.position - measured.position), .005 + 1e-9)
                self.assertLessEqual(np.rad2deg(angle_between(result.pose.quaternion, measured.quaternion)), 3. + 1e-6)
            else:
                self.fail('Frozen feedback did not bound motion planning')

    def test_joint_tracking_failure_preserves_command_and_coarse_rates(self):
        robot, planner, fine, _, q = self.make()
        feedback = q.copy()
        feedback[5] = 5.1
        result = fine.plan(FineIntent('right_x', 1.), robot.fk(feedback), feedback, .02)
        self.assertFalse(result.accepted)
        self.assertEqual(result.status, 'joint_tracking_error')
        np.testing.assert_array_equal(planner.last_joint_deg, q)
        self.assertEqual(planner.max_linear_speed_m_s, .04)


if __name__ == '__main__':
    unittest.main()
