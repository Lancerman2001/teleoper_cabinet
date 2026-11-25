"""A paired rate experiment needs a fresh, bounded low-speed stop first."""
from copy import deepcopy
from types import SimpleNamespace
import unittest

import numpy as np

from teleop_toolkit.config import validate_config
from teleop_toolkit.fine_control import FineIntent
from teleop_toolkit.math3d import Pose, angle_between
from teleop_toolkit.mode_control import ModeControlEngine
from teleop_toolkit.planner import ReachabilityPlanner
from teleop_toolkit.simulation import SimulatedRobot
from teleop_toolkit.speedup import StopValidatedPlanner
from test_full_function_limits import full_profile
from test_mode_control import Trial


def experiment_profile():
    config = full_profile()
    config['control'].update(speed_experiment=True, verify_stop_before_speedup=True,
        unlimited_motion_budget=False, motion_budget_s=60)
    config['safety'].update(max_linear_speed_m_s=.06, max_angular_speed_deg_s=18.,
        max_joint_velocity_deg_s=24., max_joint_step_deg=.48)
    config['control']['fine'].update(high_speed=True, deadzone=.15, response_exponent=1.,
        linear_speed_m_s=.08, j6_speed_deg_s=30., max_linear_speed_m_s=.08,
        max_angular_speed_deg_s=30., max_joint_velocity_deg_s=32., max_joint_step_deg=.64,
        max_position_lead_m=.005, max_orientation_lead_deg=3.)
    return config


def make_gate():
    robot = SimulatedRobot(motion_enabled=False)
    config = experiment_profile()
    planner = ReachabilityPlanner(robot.solve_ik, robot.lower_deg, robot.upper_deg,
                                  dict(config['safety'], control_rate_hz=50))
    gate = StopValidatedPlanner(planner, strict_stop=True)
    measured = robot.fk(np.zeros(6))
    gate.reset(measured, np.zeros(6))
    return robot, planner, gate, measured


def admit_motion(gate, measured):
    result = gate.plan(Pose(measured.position + [0., 0., .1], measured.quaternion),
                       measured, np.zeros(6), .02)
    gate.target_sent(SimpleNamespace(plan=result))
    gate.grip_stop_requested(123)
    return result


def stop_event():
    return dict(event='stop_confirmed', requested_monotonic_ns=123,
                elapsed_ms=180., max_joint_drift_deg=.01)


class ExperimentConfigTests(unittest.TestCase):
    def test_explicit_finite_experiment_is_valid(self):
        config = experiment_profile()
        before = deepcopy(config)
        validate_config(config, motion=True)
        self.assertEqual(config, before)

    def test_ordinary_profiles_do_not_inherit_either_higher_rate(self):
        for flag in (False, None):
            config = experiment_profile()
            if flag is None:
                del config['control']['speed_experiment']
            else:
                config['control']['speed_experiment'] = flag
            with self.subTest(flag=flag), self.assertRaises(ValueError):
                validate_config(config, motion=True)

    def test_motion_guards_and_finite_budget_cannot_be_removed(self):
        for key, value in (('speed_experiment', 'true'),
                           ('verify_grip_stop', False), ('unlimited_motion_budget', True),
                           ('full_function_trial', False), ('motion_budget_s', 60.001),
                           ('motion_budget_s', None), ('motion_budget_s', True),
                           ('motion_budget_s', float('nan')), ('motion_budget_s', 0.)):
            config = experiment_profile()
            config['control'][key] = value
            with self.subTest(key=key, value=value), self.assertRaises(ValueError):
                validate_config(config, motion=True)

    def test_startup_check_is_an_explicit_boolean_option(self):
        for enabled in (False, True):
            config = experiment_profile()
            config['control']['verify_stop_before_speedup'] = enabled
            before = deepcopy(config)
            validate_config(config, motion=True)
            self.assertEqual(config, before)
            self.assertTrue(config['control']['verify_grip_stop'])
        for invalid in (None, 0, 'false', 'missing'):
            config = experiment_profile()
            if invalid == 'missing':
                config['control'].pop('verify_stop_before_speedup')
            else:
                config['control']['verify_stop_before_speedup'] = invalid
            with self.subTest(value=invalid), self.assertRaises(ValueError):
                validate_config(config, motion=True)

    def test_candidate_rates_and_feedback_bounds_are_still_hard_caps(self):
        for key, cap in (('max_linear_speed_m_s', .06), ('max_angular_speed_deg_s', 18.),
                         ('max_joint_velocity_deg_s', 24.), ('max_joint_step_deg', .48)):
            config = experiment_profile()
            config['safety'][key] = cap + 1e-6
            with self.subTest(key=key), self.assertRaisesRegex(ValueError, key):
                validate_config(config, motion=True)
        for key, cap in (('linear_speed_m_s', .32), ('j6_speed_deg_s', 120.),
                         ('max_linear_speed_m_s', .32), ('max_angular_speed_deg_s', 120.),
                         ('max_joint_velocity_deg_s', 128.), ('max_joint_step_deg', 2.56),
                         ('max_position_lead_m', .008), ('max_orientation_lead_deg', 5.)):
            config = experiment_profile()
            config['control']['fine'][key] = cap + 1e-6
            with self.subTest(key=key), self.assertRaisesRegex(ValueError, key):
                validate_config(config, motion=True)


class StrictStopExperimentTests(unittest.TestCase):
    def test_unlocked_fine_uses_eighty_and_thirty_with_coarse_limits_restored(self):
        robot, planner, gate, measured = make_gate()
        admit_motion(gate, measured)
        gate.stop_events([stop_event()])
        gate.observe_grip(True)
        engine = ModeControlEngine(experiment_profile(), planner, robot.fk)
        for intents in ((FineIntent('right_x', -1.),),
                        (FineIntent('right_x', -1.), FineIntent('left_y', 1.))):
            planner.reset(measured, np.zeros(6))
            result = engine.fine_planner.plan(intents, measured, np.zeros(6), .02)
            self.assertTrue(result.accepted)
            self.assertAlmostEqual(result.joint_deg[5], .6)
            self.assertAlmostEqual(np.rad2deg(angle_between(result.pose.quaternion, measured.quaternion)),
                                   .6, delta=2e-6)
            if len(intents) == 2:
                self.assertAlmostEqual(np.linalg.norm(result.pose.position - measured.position), .0016)
            else:
                np.testing.assert_array_equal(result.joint_deg[:5], np.zeros(5))
            self.assertEqual(planner.max_angular_speed_deg_s, 18.)
            self.assertEqual(planner.max_joint_step_deg, .48)

    def test_initial_translation_and_joint_step_stay_at_low_rates(self):
        _, planner, gate, measured = make_gate()
        result = admit_motion(gate, measured)
        self.assertTrue(result.accepted)
        self.assertAlmostEqual(np.linalg.norm(result.pose.position - measured.position), .0004)
        self.assertLessEqual(np.max(np.abs(result.joint_deg)), .16 + 1e-9)
        self.assertLessEqual(np.linalg.norm(result.bounded_requested_pose.position - measured.position), .01 + 1e-9)
        self.assertEqual(planner.max_angular_speed_deg_s, 6.)

    def test_pass_still_requires_post_stop_grip_release(self):
        _, planner, gate, measured = make_gate()
        admit_motion(gate, measured)
        self.assertEqual(gate.stop_events([stop_event()])[0]['event'], 'speedup_stop_check_passed')
        self.assertEqual(gate.observe_grip(False), [])
        self.assertEqual(planner.max_linear_speed_m_s, .02)
        self.assertEqual(gate.observe_grip(True)[0]['event'], 'speedup_rates_enabled')
        self.assertEqual(planner.max_linear_speed_m_s, .06)
        self.assertEqual(planner.max_angular_speed_deg_s, 18.)

    def test_slow_drifting_or_incomplete_stop_evidence_cannot_unlock(self):
        for changes in ({'elapsed_ms': 1500.01}, {'max_joint_drift_deg': 1.001},
                        {'max_joint_drift_deg': None}, {'elapsed_ms': float('nan')},
                        {'elapsed_ms': True}):
            _, planner, gate, measured = make_gate()
            admit_motion(gate, measured)
            event = stop_event()
            event.update(changes)
            self.assertEqual(gate.stop_events([event])[0]['event'], 'speedup_stop_check_failed')
            self.assertEqual(gate.stage, 'failed')
            self.assertEqual(gate.observe_grip(True), [])
            previous = planner.last_joint_deg.copy()
            result = gate.plan(measured, measured, np.zeros(6), .02)
            self.assertFalse(result.accepted)
            np.testing.assert_array_equal(planner.last_joint_deg, previous)
            self.assertEqual(planner.max_linear_speed_m_s, .02)

    def test_stop_up_to_one_point_five_seconds_passes_but_still_requires_release(self):
        for elapsed in (1051.928627, 1499.99, 1500.):
            with self.subTest(elapsed_ms=elapsed):
                _, planner, gate, measured = make_gate()
                admit_motion(gate, measured)
                evidence = dict(stop_event(), elapsed_ms=elapsed, max_joint_drift_deg=.441)
                self.assertEqual(gate.stop_events([evidence])[0]['event'],
                                 'speedup_stop_check_passed')
                self.assertEqual(gate.stage, 'release_before_faster')
                self.assertEqual(gate.observe_grip(False), [])
                self.assertEqual(planner.max_linear_speed_m_s, .02)
                self.assertEqual(gate.observe_grip(True)[0]['event'], 'speedup_rates_enabled')

    def test_old_or_idle_stop_cannot_admit_this_experiment(self):
        _, _, gate, measured = make_gate()
        gate.grip_stop_requested(123)
        self.assertEqual(gate.stop_events([stop_event()]), [])
        admit_motion(gate, measured)
        event = stop_event()
        event['requested_monotonic_ns'] = 122
        self.assertEqual(gate.stop_events([event]), [])
        self.assertEqual(gate.observe_grip(True), [])

    def test_fine_switch_is_blocked_until_strict_gate_unlocks(self):
        trial = Trial()
        trial.config = experiment_profile()
        _, planner, gate, measured = make_gate()
        trial.engine = ModeControlEngine(trial.config, planner, trial.robot.fk)
        trial.engine.planner = gate
        trial.engine.speed_gate = gate
        trial.arm_coarse_inputs()
        decision = trial.step(y=True)
        self.assertEqual(trial.engine.control_mode, 'coarse')
        self.assertEqual(decision.status, 'speedup_stop_check_required')
        admit_motion(gate, measured)
        gate.stop_events([stop_event()])
        gate.observe_grip(True)
        trial.step(y=False)
        trial.step(y=True)
        self.assertEqual(trial.engine.control_mode, 'fine')
        trial.step(grip=1.)
        result = trial.step(grip=1., right=(0., 1.)).plan
        self.assertTrue(result.accepted)
        self.assertAlmostEqual(np.linalg.norm(result.pose.position - measured.position), .0016)
        self.assertEqual(planner.max_linear_speed_m_s, .06)


if __name__ == '__main__':
    unittest.main()
