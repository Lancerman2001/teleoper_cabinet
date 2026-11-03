"""Fine-only higher rates keep the coarse cap and every planning guard."""
from copy import deepcopy
from types import SimpleNamespace
import unittest

import numpy as np

from teleop_toolkit.config import load_config
from teleop_toolkit.fine_control import FineIntent, FinePlanner, select_stick_axes
from teleop_toolkit.math3d import Pose, angle_between, euler_to_quat
from teleop_toolkit.mode_control import ModeControlEngine
from teleop_toolkit.planner import ReachabilityPlanner
from teleop_toolkit.simulation import SimulatedRobot


class FineSpeedLimitsTests(unittest.TestCase):
    def make(self, *, angular=12., joints=None, **limits):
        robot = SimulatedRobot()
        q = np.zeros(6) if joints is None else np.asarray(joints, dtype=float)
        config = dict(max_linear_speed_m_s=.03, max_angular_speed_deg_s=9.,
            max_joint_velocity_deg_s=12., max_joint_step_deg=.24,
            max_joint_tracking_error_deg=5., max_position_lead_m=.05,
            max_orientation_lead_deg=20., control_rate_hz=50.,
            joint_limit_margin_deg=10., ik_backtrack_steps=5,
            intent_policy='bounded', pose_progress_policy='independent',
            workspace={axis: {'min': -1., 'max': 1.} for axis in 'xyz'})
        config.update(limits)
        p = ReachabilityPlanner(robot.solve_ik, robot.lower_deg, robot.upper_deg, config)
        measured = robot.fk(q).normalized()
        p.reset(measured, q)
        fine = FinePlanner(p, robot.fk, linear_speed_m_s=.02, j6_speed_deg_s=12.,
                           max_angular_speed_deg_s=angular)
        return robot, p, fine, measured, q

    def test_explicit_fine_cap_reaches_twelve_and_coarse_stays_nine(self):
        robot, p, fine, measured, q = self.make()
        result = fine.plan(FineIntent('right_x', -1.), measured, q, .02)
        self.assertTrue(result.accepted)
        self.assertAlmostEqual(result.joint_deg[5], .24)
        np.testing.assert_array_equal(result.joint_deg[:5], q[:5])
        self.assertEqual(p.max_angular_speed_deg_s, 9.)
        # Coarse planning on the same object still obeys its original 9°/s.
        p.reset(measured, q)
        goal = Pose(measured.position.copy(), euler_to_quat([0., 0., np.deg2rad(1.)]))
        coarse = p.plan(goal, measured, q, .02)
        self.assertTrue(coarse.accepted)
        angle = np.rad2deg(angle_between(coarse.pose.quaternion, measured.quaternion))
        self.assertAlmostEqual(angle, .18, delta=2e-6)
        self.assertLessEqual(angle, .18+1e-9)
        self.assertEqual(p.config['max_angular_speed_deg_s'], 9.)

    def test_missing_override_retains_legacy_global_clipping(self):
        _, p, fine, measured, q = self.make(angular=None)
        result = fine.plan(FineIntent('right_x', -1.), measured, q, .02)
        self.assertTrue(result.accepted)
        self.assertAlmostEqual(result.joint_deg[5], .18)
        self.assertEqual(p.max_angular_speed_deg_s, 9.)

    def test_translation_reaches_twenty_mm_s_with_combined_vector_limit(self):
        for intents in ((FineIntent('right_y', 1.),),
                        (FineIntent('right_y', 1.), FineIntent('left_x', -1.))):
            with self.subTest(intents=intents):
                _, p, fine, measured, q = self.make()
                result = fine.plan(intents, measured, q, .02)
                self.assertTrue(result.accepted)
                self.assertAlmostEqual(np.linalg.norm(result.pose.position-measured.position), .0004)
                self.assertEqual(p.max_angular_speed_deg_s, 9.)

    def test_combined_rotation_and_translation_use_same_fine_cap_in_ik(self):
        _, p, fine, measured, q = self.make()
        result = fine.plan((FineIntent('right_x', -1.), FineIntent('left_y', 1.)),
                           measured, q, .02)
        self.assertTrue(result.accepted)
        self.assertAlmostEqual(result.joint_deg[5], .24)
        np.testing.assert_allclose(result.pose.position-measured.position, [0., 0., .0004], atol=1e-12)
        self.assertEqual(p.max_angular_speed_deg_s, 9.)
        self.assertEqual(p.pose_progress_policy, 'independent')

    def test_tool_y_sign_flip_changes_only_selected_horizontal_direction(self):
        _, p, fine, measured, q = self.make()
        intents = select_stick_axes((0., 0.), (-1., .4), axis_signs={'left_x': -1})
        self.assertEqual(intents, (FineIntent('left_x', 1.),))
        result = fine.plan(intents, measured, q, .02)
        self.assertTrue(result.accepted)
        np.testing.assert_allclose(result.pose.position-measured.position, [0., -.0004, 0.], atol=1e-12)
        self.assertEqual(p.max_angular_speed_deg_s, 9.)

    def test_higher_fine_rate_still_obeys_joint_step_and_joint_velocity(self):
        for limits in ({'max_joint_step_deg': .1}, {'max_joint_velocity_deg_s': 3.}):
            with self.subTest(limits=limits):
                _, p, fine, measured, q = self.make(**limits)
                result = fine.plan(FineIntent('right_x', -1.), measured, q, .02)
                self.assertTrue(result.accepted)
                bound = min(p.max_joint_step_deg, p.max_joint_velocity_deg_s*.02)
                self.assertLessEqual(result.joint_deg[5], bound+1e-12)
                self.assertEqual(p.max_angular_speed_deg_s, 9.)

    def test_joint_limit_and_tracking_rejection_restore_coarse_cap(self):
        _, p, fine, measured, q = self.make(joints=[0., 0., 0., 0., 0., 160.])
        rejected = fine.plan(FineIntent('right_x', -1.), measured, q, .02)
        self.assertFalse(rejected.accepted)
        self.assertEqual(rejected.status, 'joint_limit')
        self.assertEqual(p.max_angular_speed_deg_s, 9.)
        np.testing.assert_array_equal(p.last_joint_deg, q)
        robot, p, fine, measured, q = self.make()
        current = q.copy(); current[5] = 5.1
        rejected = fine.plan(FineIntent('right_x', -1.), robot.fk(current), current, .02)
        self.assertFalse(rejected.accepted)
        self.assertEqual(rejected.status, 'joint_tracking_error')
        self.assertEqual(p.max_angular_speed_deg_s, 9.)
        np.testing.assert_array_equal(p.last_joint_deg, q)

    def test_ik_rejection_and_exception_restore_cap_without_committing(self):
        for failure in ('reject', 'raise'):
            with self.subTest(failure=failure):
                _, p, fine, measured, q = self.make()
                def ik(pose, seed):
                    if failure == 'raise':
                        raise RuntimeError('synthetic IK exception')
                    return None
                p.ik = ik
                if failure == 'raise':
                    with self.assertRaisesRegex(RuntimeError, 'synthetic IK exception'):
                        fine.plan(FineIntent('left_y', 1.), measured, q, .02)
                else:
                    result = fine.plan(FineIntent('left_y', 1.), measured, q, .02)
                    self.assertFalse(result.accepted)
                    self.assertEqual(result.status, 'ik_no_solution')
                self.assertEqual(p.max_angular_speed_deg_s, 9.)
                self.assertEqual(p.pose_progress_policy, 'independent')
                self.assertEqual(p.backtracks, 5)
                np.testing.assert_array_equal(p.last_joint_deg, q)

    def test_fk_fault_after_accepted_ik_restores_cap_and_command_state(self):
        robot, p, fine, measured, q = self.make()
        def fk(joints):
            if np.any(np.asarray(joints) != q):
                raise RuntimeError('synthetic FK exception')
            return robot.fk(joints)
        fine.fk = fk
        with self.assertRaisesRegex(RuntimeError, 'synthetic FK exception'):
            fine.plan(FineIntent('left_y', 1.), measured, q, .02)
        self.assertEqual(p.max_angular_speed_deg_s, 9.)
        np.testing.assert_array_equal(p.last_joint_deg, q)
        np.testing.assert_allclose(p.last_pose.position, measured.position)

    def test_actual_fk_angular_limit_is_still_checked_at_twelve(self):
        robot, p, fine, measured, q = self.make()
        def fk(joints):
            result = robot.fk(joints)
            if np.any(np.asarray(joints) != q):
                return Pose(result.position, euler_to_quat([0., 0., np.deg2rad(.3)]))
            return result
        fine.fk = fk
        result = fine.plan(FineIntent('left_y', 1.), measured, q, .02)
        self.assertFalse(result.accepted)
        self.assertEqual(result.status, 'angular_speed_limit')
        self.assertEqual(p.max_angular_speed_deg_s, 9.)
        np.testing.assert_array_equal(p.last_joint_deg, q)

    def test_invalid_explicit_caps_are_rejected(self):
        for value in (True, 0., -1., float('nan'), float('inf'), '12'):
            with self.subTest(value=value), self.assertRaises(ValueError):
                self.make(angular=value)

    def test_mode_engine_passes_fine_cap_and_restores_coarse_after_switch(self):
        robot, p, _, _, _ = self.make()
        config = deepcopy(load_config())
        config['control']['fine'] = dict(enabled=True, axes_confirmed=True,
            linear_speed_m_s=.02, j6_speed_deg_s=12., max_angular_speed_deg_s=12.)
        engine = ModeControlEngine(config, p, robot.fk)
        i = 0
        def tick(*, grip=0., y=False, right=(0., 0.)):
            nonlocal i
            i += 1
            now = 1_000_000_000+i*20_000_000
            stamp = i*20_000_000
            engine.set_motion_controls(dict(valid=True, timestamp_ns=stamp, pc_read_ns=now,
                right_axis=right, left_axis=(0., 0.), left_y=y))
            frame = SimpleNamespace(timestamp_ns=stamp,
                right_pose=np.array([.2, .5, -.3, 0., 0., 0., 1.]),
                right_grip=grip, right_trigger=0., right_a=False, right_b=False)
            return engine.tick(frame, robot.read(now), now)
        tick(); tick(); tick(y=True); tick(grip=1.)
        self.assertEqual(engine.control_mode, 'fine')
        result = tick(grip=1., right=(-1., 0.))
        self.assertTrue(result.plan.accepted)
        self.assertAlmostEqual(result.plan.joint_deg[5], .24)
        robot.send_joint(result.plan.joint_deg)
        released = tick()
        self.assertTrue(released.request_stop)
        tick(); switched = tick(y=True)
        self.assertEqual(engine.control_mode, 'coarse')
        self.assertEqual(switched.status, 'press_trigger_to_align')
        self.assertEqual(engine.planner.max_angular_speed_deg_s, 9.)


if __name__ == '__main__':
    unittest.main()
