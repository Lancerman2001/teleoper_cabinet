"""Fine-only 40mm/s and 24deg/s planning; no physical SDK initialization."""
from copy import deepcopy
from types import SimpleNamespace
import unittest

import numpy as np

from teleop_toolkit.config import load_config
from teleop_toolkit.fine_control import FineIntent, FinePlanner
from teleop_toolkit.math3d import Pose, angle_between, euler_to_quat
from teleop_toolkit.mode_control import ModeControlEngine
from teleop_toolkit.planner import ReachabilityPlanner
from teleop_toolkit.simulation import SimulatedRobot


COARSE = dict(max_linear_speed_m_s=.03, max_angular_speed_deg_s=9.,
              max_joint_velocity_deg_s=12., max_joint_step_deg=.24)
FINE = dict(max_linear_speed_m_s=.04, max_angular_speed_deg_s=24.,
            max_joint_velocity_deg_s=24., max_joint_step_deg=.48)


class FineDoubleLimitsTests(unittest.TestCase):
    def make(self, fine_limits=None, *, joints=None):
        robot = SimulatedRobot()
        q = np.zeros(6) if joints is None else np.asarray(joints, dtype=float)
        config = dict(COARSE, max_joint_tracking_error_deg=5., max_position_lead_m=.05,
            max_orientation_lead_deg=20., control_rate_hz=50., joint_limit_margin_deg=10.,
            ik_backtrack_steps=5, intent_policy='bounded', pose_progress_policy='independent',
            workspace={axis: {'min': -1., 'max': 1.} for axis in 'xyz'})
        p = ReachabilityPlanner(robot.solve_ik, robot.lower_deg, robot.upper_deg, config)
        measured = robot.fk(q).normalized()
        p.reset(measured, q)
        fine = FinePlanner(p, robot.fk, linear_speed_m_s=.04, j6_speed_deg_s=24.,
                           **(FINE if fine_limits is None else fine_limits))
        return robot, p, fine, measured, q

    def assert_coarse_restored(self, planner):
        self.assertEqual({k: getattr(planner, k) for k in COARSE}, COARSE)
        self.assertEqual({k: planner.config[k] for k in COARSE}, COARSE)

    def test_j6_reaches_twenty_four_and_delayed_dt_does_not_enlarge_step(self):
        for dt in (.02, 2.):
            with self.subTest(dt=dt):
                _, p, fine, measured, q = self.make()
                result = fine.plan(FineIntent('right_x', -1.), measured, q, dt)
                self.assertTrue(result.accepted)
                self.assertAlmostEqual(result.joint_deg[5], .48)
                np.testing.assert_array_equal(result.joint_deg[:5], q[:5])
                self.assert_coarse_restored(p)

    def test_translation_reaches_forty_with_one_combined_norm_limit(self):
        for intents in ((FineIntent('right_y', 1.),),
                        (FineIntent('right_y', 1.), FineIntent('left_x', -1.))):
            with self.subTest(intents=intents):
                _, p, fine, measured, q = self.make()
                result = fine.plan(intents, measured, q, .02)
                self.assertTrue(result.accepted)
                self.assertAlmostEqual(np.linalg.norm(result.pose.position-measured.position), .0008)
                self.assert_coarse_restored(p)

    def test_combined_rotation_translation_share_all_fine_limits(self):
        _, p, fine, measured, q = self.make()
        result = fine.plan((FineIntent('right_x', -1.), FineIntent('left_y', 1.)),
                           measured, q, .02)
        self.assertTrue(result.accepted)
        self.assertAlmostEqual(result.joint_deg[5], .48)
        np.testing.assert_allclose(result.pose.position-measured.position, [0., 0., .0008], atol=1e-12)
        self.assertEqual(p.pose_progress_policy, 'independent')
        self.assert_coarse_restored(p)

    def test_subsequent_coarse_move_retains_all_original_rates(self):
        _, p, fine, measured, q = self.make()
        fine.plan(FineIntent('right_x', -1.), measured, q, .02)
        p.reset(measured, q)
        target = Pose(measured.position+np.array([0., 0., .003]),
                      euler_to_quat([0., 0., np.deg2rad(1.)]))
        coarse = p.plan(target, measured, q, .02)
        self.assertTrue(coarse.accepted)
        self.assertAlmostEqual(np.linalg.norm(coarse.pose.position-measured.position), .0006)
        self.assertAlmostEqual(np.rad2deg(angle_between(coarse.pose.quaternion, measured.quaternion)),
                               .18, delta=2e-6)
        self.assertLessEqual(np.max(np.abs(coarse.joint_deg-q)), .24+1e-12)
        self.assert_coarse_restored(p)

    def test_omitted_overrides_keep_legacy_global_clipping(self):
        _, p, fine, measured, q = self.make({})
        self.assertEqual(fine.linear_speed_m_s, .03)
        self.assertEqual(fine.j6_speed_deg_s, 9.)
        result = fine.plan(FineIntent('right_x', -1.), measured, q, .02)
        self.assertTrue(result.accepted)
        self.assertAlmostEqual(result.joint_deg[5], .18)
        self.assert_coarse_restored(p)

    def test_explicit_lower_joint_velocity_and_step_are_enforced(self):
        for change in ({'max_joint_velocity_deg_s': 3.}, {'max_joint_step_deg': .1}):
            with self.subTest(change=change):
                limits = dict(FINE, **change)
                _, p, fine, measured, q = self.make(limits)
                result = fine.plan(FineIntent('right_x', -1.), measured, q, .02)
                self.assertTrue(result.accepted)
                self.assertLessEqual(result.joint_deg[5],
                    min(limits['max_joint_velocity_deg_s']*.02, limits['max_joint_step_deg'])+1e-12)
                self.assert_coarse_restored(p)

    def test_position_and_orientation_lead_bounds_remain_two_mm_and_two_degrees(self):
        for intent, expected in ((FineIntent('left_y', 1.), 'position_lead_limit'),
                                 (FineIntent('right_x', -1.), 'orientation_lead_limit')):
            _, p, fine, measured, q = self.make()
            rejected = []
            for _ in range(24):
                result = fine.plan(intent, measured, q, .02)
                self.assertLessEqual(np.linalg.norm(p.last_pose.position-measured.position), .002+1e-12)
                self.assertLessEqual(angle_between(p.last_pose.quaternion, measured.quaternion),
                                     np.deg2rad(2.)+1e-12)
                self.assert_coarse_restored(p)
                if not result.accepted:
                    rejected.append(result.status)
            self.assertIn(expected, rejected)

    def test_joint_margin_tracking_and_neutral_rejection_restore_every_limit(self):
        _, p, fine, measured, q = self.make(joints=[0., 0., 0., 0., 0., 160.])
        result = fine.plan(FineIntent('right_x', -1.), measured, q, .02)
        self.assertFalse(result.accepted)
        self.assertEqual(result.status, 'joint_limit')
        np.testing.assert_array_equal(p.last_joint_deg, q)
        self.assert_coarse_restored(p)
        robot, p, fine, measured, q = self.make()
        current = q.copy(); current[5] = 5.1
        result = fine.plan(FineIntent('right_x', -1.), robot.fk(current), current, .02)
        self.assertEqual(result.status, 'joint_tracking_error')
        self.assert_coarse_restored(p)
        neutral = fine.plan((), measured, q, .02)
        self.assertEqual(neutral.status, 'fine_stick_neutral')
        self.assert_coarse_restored(p)

    def test_ik_rejection_or_exception_restore_all_limits_and_state(self):
        for failure in ('reject', 'raise'):
            with self.subTest(failure=failure):
                _, p, fine, measured, q = self.make()
                def ik(pose, seed):
                    self.assertEqual({k:getattr(p,k) for k in FINE}, FINE)
                    if failure == 'raise':
                        raise RuntimeError('synthetic IK fault')
                    return None
                p.ik = ik
                if failure == 'raise':
                    with self.assertRaisesRegex(RuntimeError, 'synthetic IK fault'):
                        fine.plan(FineIntent('left_y', 1.), measured, q, .02)
                else:
                    self.assertFalse(fine.plan(FineIntent('left_y', 1.), measured, q, .02).accepted)
                self.assert_coarse_restored(p)
                np.testing.assert_array_equal(p.last_joint_deg, q)
                self.assertEqual(p.pose_progress_policy, 'independent')

    def test_fk_exception_after_accepted_ik_restores_limits_and_state(self):
        robot, p, fine, measured, q = self.make()
        def fk(joints):
            if np.any(np.asarray(joints) != q):
                raise RuntimeError('synthetic FK fault')
            return robot.fk(joints)
        fine.fk = fk
        with self.assertRaisesRegex(RuntimeError, 'synthetic FK fault'):
            fine.plan(FineIntent('left_y', 1.), measured, q, .02)
        self.assert_coarse_restored(p)
        np.testing.assert_array_equal(p.last_joint_deg, q)

    def test_actual_fk_linear_and_angular_limits_are_still_checked(self):
        for fault, expected in (('linear', 'linear_speed_limit'), ('angular', 'angular_speed_limit')):
            with self.subTest(fault=fault):
                robot, p, fine, measured, q = self.make()
                if fault == 'linear':
                    def ik(pose, seed):
                        result = robot.solve_ik(pose, seed)
                        result[0] += .1  # 1mm residual exceeds the 0.8mm nominal step.
                        return result
                    p.ik = ik
                else:
                    def fk(joints):
                        result = robot.fk(joints)
                        if np.any(np.asarray(joints) != q):
                            return Pose(result.position, euler_to_quat([0., 0., np.deg2rad(.6)]))
                        return result
                    fine.fk = fk
                result = fine.plan(FineIntent('left_y', 1.), measured, q, .02)
                self.assertFalse(result.accepted)
                self.assertEqual(result.status, expected)
                self.assert_coarse_restored(p)
                np.testing.assert_array_equal(p.last_joint_deg, q)

    def test_invalid_optional_limits_do_not_mutate_shared_planner(self):
        for name in FINE:
            for value in (True, 0., -1., float('nan'), float('inf'), '24'):
                with self.subTest(name=name, value=value), self.assertRaises(ValueError):
                    self.make(dict(FINE, **{name:value}))

    def test_mode_engine_passes_all_fine_limits_and_restores_after_switch(self):
        robot, p, _, _, _ = self.make()
        config = deepcopy(load_config())
        config['control']['fine'] = dict(FINE, enabled=True, axes_confirmed=True,
            linear_speed_m_s=.04, j6_speed_deg_s=24.)
        engine = ModeControlEngine(config, p, robot.fk)
        i = 0
        def tick(*, grip=0., y=False, right=(0., 0.)):
            nonlocal i
            i += 1
            now, stamp = 1_000_000_000+i*20_000_000, i*20_000_000
            engine.set_motion_controls(dict(valid=True, timestamp_ns=stamp, pc_read_ns=now,
                right_axis=right, left_axis=(0., 0.), left_y=y))
            frame = SimpleNamespace(timestamp_ns=stamp,
                right_pose=np.array([.2, .5, -.3, 0., 0., 0., 1.]),
                right_grip=grip, right_trigger=0., right_a=False, right_b=False)
            return engine.tick(frame, robot.read(now), now)
        tick(); tick(); tick(y=True); tick(grip=1.)
        result = tick(grip=1., right=(-1., 0.))
        self.assertTrue(result.plan.accepted)
        self.assertAlmostEqual(result.plan.joint_deg[5], .48)
        robot.send_joint(result.plan.joint_deg)
        self.assertTrue(tick().request_stop)
        tick(); tick(y=True)
        self.assertEqual(engine.control_mode, 'coarse')
        self.assert_coarse_restored(p)


if __name__ == '__main__':
    unittest.main()
