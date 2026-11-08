"""Continuous World Z motion near feedback bounds; never expand the hard lead."""
import unittest
from unittest.mock import patch
from copy import deepcopy

import numpy as np

from teleop_toolkit.config import validate_config
from teleop_toolkit.fine_control import FineIntent
from teleop_toolkit.mode_control import ModeControlEngine
from teleop_toolkit.planner import ReachabilityPlanner
from teleop_toolkit.simulation import SimulatedRobot
from test_mode_control import Trial
from test_speed_experiment import experiment_profile
import test_speed_experiment_runtime as experiment_runtime_tests
from test_speed_experiment_runtime import ExperimentRobot, ExperimentSource


class FineFeedbackWaitTests(unittest.TestCase):
    def make(self, *, enabled=True):
        config = experiment_profile()
        config['control']['fine']['wait_for_feedback'] = enabled
        validate_config(config, motion=True)
        robot = SimulatedRobot(motion_enabled=False)
        planner = ReachabilityPlanner(robot.solve_ik, robot.lower_deg, robot.upper_deg,
            dict(config['safety'], control_rate_hz=50))
        engine = ModeControlEngine(config, planner, robot.fk)
        planner.reset(robot.fk(np.zeros(6)), np.zeros(6))
        return robot, planner, engine.fine_planner

    def boundary(self, planner, robot, lead=.00499):
        q = np.zeros(6)
        q[2] = lead / .01
        planner.reset(robot.fk(q), q)
        return q

    def test_boundary_wait_keeps_target_then_resumes_without_reengaging_grip(self):
        robot, planner, fine = self.make()
        target = self.boundary(planner, robot)
        measured_q = np.zeros(6)
        result = fine.plan(FineIntent('left_y', 1.), robot.fk(measured_q), measured_q, .02)
        self.assertTrue(result.accepted)
        self.assertEqual(result.status, 'fine_waiting_for_feedback')
        np.testing.assert_array_equal(result.joint_deg, target)
        self.assertEqual(result.scale, 0.)
        # The same held direction continues from the old command after feedback catches up.
        result = fine.plan(FineIntent('left_y', 1.), robot.fk(target), target, .02)
        self.assertTrue(result.accepted)
        self.assertGreater(result.pose.position[2] - robot.fk(measured_q).position[2], .005)
        self.assertLessEqual(np.linalg.norm(result.pose.position - robot.fk(target).position), .005)
        self.assertEqual((robot.arm_tx, robot.gripper_tx, robot.stop_count), (0, 0, 0))

    def test_legacy_boundary_behavior_is_preserved_without_opt_in(self):
        robot, planner, fine = self.make(enabled=False)
        self.boundary(planner, robot)
        result = fine.plan(FineIntent('left_y', 1.), robot.fk(np.zeros(6)), np.zeros(6), .02)
        self.assertFalse(result.accepted)
        self.assertEqual(result.status, 'position_lead_limit')

    def test_actual_hard_bound_and_joint_tracking_still_stop_immediately(self):
        for change, expected in (('lead', 'position_lead_limit'), ('tracking', 'joint_tracking_error')):
            robot, planner, fine = self.make()
            self.boundary(planner, robot, .0051 if change == 'lead' else .004)
            measured = np.zeros(6)
            if change == 'tracking':
                measured[5] = 5.1
            previous = planner.last_joint_deg.copy()
            result = fine.plan(FineIntent('left_y', 1.), robot.fk(measured), measured, .02)
            self.assertFalse(result.accepted)
            self.assertEqual(result.status, expected)
            np.testing.assert_array_equal(planner.last_joint_deg, previous)

    def test_frozen_feedback_wait_expires_after_one_second(self):
        robot, planner, fine = self.make()
        self.boundary(planner, robot)
        for stamp, accepted in ((1_000_000_000, True), (1_990_000_000, True), (2_000_000_000, False)):
            with patch('teleop_toolkit.fine_control.time.monotonic_ns', return_value=stamp):
                result = fine.plan(FineIntent('left_y', 1.), robot.fk(np.zeros(6)), np.zeros(6), .02)
            self.assertEqual(result.accepted, accepted)
        self.assertEqual(result.status, 'fine_feedback_wait_timeout')

    def test_world_z_remains_continuous_with_delayed_and_noisy_feedback(self):
        robot, planner, fine = self.make()
        measured_q = np.zeros(6)
        waiting = 0
        for i in range(250):
            feedback = measured_q.copy()
            feedback[2] += -.008 if i % 9 == 0 else 0.  # 0.08 mm measurement variation.
            with patch('teleop_toolkit.fine_control.time.monotonic_ns', return_value=1_000_000_000 + i * 20_000_000):
                result = fine.plan(FineIntent('left_y', 1.), robot.fk(feedback), feedback, .02)
            self.assertTrue(result.accepted, (i, result.status))
            self.assertLessEqual(np.linalg.norm(result.pose.position - robot.fk(feedback).position), .005 + 1e-9)
            waiting += result.status == 'fine_waiting_for_feedback'
            if i >= 12:  # Initial transport/servo delay, then a slow follower.
                measured_q += .08 * (result.joint_deg - measured_q)
        self.assertGreater(waiting, 0)
        self.assertGreater(robot.fk(measured_q).position[2] - .35, .02)
        self.assertEqual(planner.max_linear_speed_m_s, .06)
        self.assertEqual(planner.max_joint_step_deg, .48)

    def test_wait_target_must_still_satisfy_joint_margin(self):
        robot, planner, fine = self.make()
        target = self.boundary(planner, robot)
        target[0] = 160.1
        planner.reset(robot.fk(target), target)
        measured = target.copy()
        measured[2] = 0.
        result = fine.plan(FineIntent('left_y', 1.), robot.fk(measured), measured, .02)
        self.assertFalse(result.accepted)
        self.assertEqual(result.status, 'joint_limit')

    def test_ik_failure_cannot_turn_into_an_accepted_wait(self):
        robot, planner, fine = self.make()
        planner.ik = lambda *_: None
        result = fine.plan(FineIntent('left_y', 1.), robot.fk(np.zeros(6)), np.zeros(6), .02)
        self.assertFalse(result.accepted)
        self.assertNotEqual(result.status, 'fine_waiting_for_feedback')

    def test_wait_flag_is_strict_boolean(self):
        for value in (None, 0, 1, 'true', []):
            config = experiment_profile()
            config['control']['fine']['wait_for_feedback'] = value
            with self.subTest(value=value), self.assertRaisesRegex(ValueError, 'wait_for_feedback'):
                validate_config(config)

    def trial_waiting(self):
        trial = Trial()
        trial.config = experiment_profile()
        trial.config['control']['fine']['wait_for_feedback'] = True
        trial.engine = ModeControlEngine(trial.config, trial.planner, trial.robot.fk)
        trial.enter_fine()
        trial.step(grip=1., left=(0., 1.))
        self.boundary(trial.planner, trial.robot)
        decision = trial.step(grip=1., left=(0., 1.))
        self.assertEqual(decision.status, 'fine_waiting_for_feedback')
        self.assertFalse(decision.request_stop)
        return trial

    def test_grip_release_and_neutral_still_request_stop_while_waiting(self):
        for buttons in ({'grip': 0.}, {'grip': 1., 'left': (0., 0.)}):
            trial = self.trial_waiting()
            decision = trial.step(**buttons)
            self.assertTrue(decision.request_stop)
            self.assertIsNone(trial.engine.fine_planner._feedback_wait_started_ns)

    def test_input_loss_stops_wait_and_clears_its_timer(self):
        trial = self.trial_waiting()
        decision = trial.step(grip=1., left=(0., 1.), valid=False)
        self.assertTrue(decision.request_stop)
        self.assertEqual(decision.state, 'WAIT_TRACKING')
        self.assertIsNone(trial.engine.fine_planner._feedback_wait_started_ns)


class WorldZSource(ExperimentSource):
    def read(self):
        frame = super().read()
        frame.right_grip = float(5 <= self.i < 10 or 30 <= self.i < 80)
        frame.right_trigger = float(self.i == 3)
        return frame

    def read_motion_controls(self):
        return dict(valid=True, timestamp_ns=self.i * 20_000_000,
            pc_read_ns=self.clock.monotonic_ns(), right_axis=(0., 0.),
            left_axis=(0., float(31 <= self.i < 80)), left_y=self.i in (4, 28))


class DelayedWorldZRobot(ExperimentRobot):
    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self.target = self.joint_deg.copy()
        self.last_read = self.clock.monotonic()
        self.z_started = None

    def send_joint(self, joints):
        measured = self.joint_deg.copy()
        super().send_joint(joints)
        self.target = self.joint_deg.copy()
        self.joint_deg = measured
        if self.z_started is None and abs(self.target[2] - measured[2]) > 1e-6:
            self.z_started = self.clock.monotonic()

    def read(self, now_ns=None):
        now = self.clock.monotonic()
        dt = now - self.last_read
        self.last_read = now
        if self.z_started is None or now - self.z_started >= .24:
            self.joint_deg += (1. - np.exp(-dt / .2)) * (self.target - self.joint_deg)
        return super().read(now_ns)

    def stop(self):
        self.target = self.joint_deg.copy()
        return super().stop()


class FineFeedbackWaitRuntimeTests(unittest.TestCase):
    def test_real_loop_continues_world_z_beyond_five_mm_then_stops_on_release(self):
        config = experiment_profile()
        config['control']['fine']['wait_for_feedback'] = True
        with patch('test_speed_experiment_runtime.experiment_profile', side_effect=lambda: deepcopy(config)), \
             patch('test_speed_experiment_runtime.ExperimentSource', WorldZSource), \
             patch('test_speed_experiment_runtime.ExperimentRobot', DelayedWorldZRobot):
            trial = experiment_runtime_tests.SpeedExperimentRuntimeTests().exercise()
        self.assertIsNone(trial.error, trial.console)
        fine = [r for r in trial.rows if r.get('control_mode') == 'fine']
        self.assertTrue(any(r['status'] == 'fine_waiting_for_feedback' for r in fine), trial.console)
        self.assertFalse(any(r['status'] == 'position_lead_limit' for r in fine))
        positions = [np.array(r['control_feedback_pose']['position_m']) for r in fine]
        self.assertGreater(max(p[2] for p in positions) - min(p[2] for p in positions), .005)
        for row in fine:
            if row.get('command_pose'):
                self.assertLessEqual(np.linalg.norm(np.array(row['command_pose']['position_m']) -
                    row['control_feedback_pose']['position_m']), .005 + 1e-9)
        released = next(e for e in trial.events if e['event'] == 'grip_release_observed'
                        and e['pc_monotonic_ns'] > fine[-1]['pc_monotonic_ns'] - 500_000_000)
        self.assertFalse(any(t > released['pc_monotonic_ns'] for t in trial.robot.sent_times))


if __name__ == '__main__':
    unittest.main()
