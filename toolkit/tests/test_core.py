"""Behavioral tests of frame invariance and bounded, failure-aware planning."""

import unittest

import numpy as np

from teleop_toolkit.mapping import SessionMapper
from teleop_toolkit.math3d import (Pose, angle_between, euler_to_quat,
                                  interpolate_pose, matrix_to_quat,
                                  pose_from_controller, pose_from_xr,
                                  quat_to_euler, quat_to_matrix, slerp)
from teleop_toolkit.planner import ReachabilityPlanner


def pose(position=(0, 0, 0), euler=(0, 0, 0)):
    return Pose(np.array(position, dtype=float), euler_to_quat(euler))


def xr(position, rotation):
    quaternion = matrix_to_quat(rotation)
    return np.concatenate([position, quaternion[[1, 2, 3, 0]]])


class PoseMathTests(unittest.TestCase):
    def test_rotations_roundtrip_at_half_turn_and_euler_branch(self):
        for angles in [(0, 0, 0), (np.pi, 0, 0), (0, np.pi, 0), (0, 0, np.pi),
                       (1.2, -1.4, 2.9), (-2.6, .9, -3.0)]:
            with self.subTest(angles=angles):
                q = euler_to_quat(angles)
                reconstructed = matrix_to_quat(quat_to_matrix(q))
                self.assertLess(angle_between(q, reconstructed), 1e-12)
                self.assertLess(angle_between(q, euler_to_quat(quat_to_euler(q))), 1e-12)

    def test_quaternion_sign_does_not_produce_motion(self):
        q = euler_to_quat([.3, .2, -.9])
        self.assertLess(angle_between(q, -q), 1e-12)
        self.assertLess(angle_between(q, slerp(q, -q, .5)), 1e-12)

    def test_sdk_pose_formats_match_and_xr_order_is_converted(self):
        p = pose([.4, -.2, .7], [.2, -.1, .3])
        raw = np.r_[p.position, p.quaternion].tolist()
        nested = {"position": dict(zip(("x", "y", "z"), p.position)),
                  "quaternion": dict(zip(("w", "x", "y", "z"), p.quaternion))}
        for decoded in (pose_from_controller(raw), pose_from_controller(nested),
                        pose_from_controller([.4, -.2, .7, .2, -.1, .3]),
                        pose_from_xr(xr(p.position, quat_to_matrix(p.quaternion))),
                        pose_from_controller(p.as_dict())):
            np.testing.assert_allclose(decoded.position, p.position)
            self.assertLess(angle_between(decoded.quaternion, p.quaternion), 1e-12)

    def test_invalid_rotation_or_pose_is_rejected(self):
        with self.assertRaises(ValueError):
            matrix_to_quat(np.diag([1, 1, -1]))
        with self.assertRaises(ValueError):
            matrix_to_quat(np.eye(3) * 2)
        with self.assertRaises(ValueError):
            pose_from_xr([0] * 7)
        with self.assertRaises(ValueError):
            Pose([np.nan, 0, 0], [1, 0, 0, 0]).normalized()
        with self.assertRaises(ValueError):
            interpolate_pose(pose(), pose(), 1.1)


class SessionMappingTests(unittest.TestCase):
    def test_no_motion_until_trigger_and_grip_first_frame_is_current_robot(self):
        mapper = SessionMapper()
        hand = xr([8, 20, -3], np.eye(3))
        measured = pose([.4, -.1, .6], [.1, -.2, 1.3])
        self.assertIsNone(mapper.update(hand, True, measured))
        self.assertFalse(mapper.active)
        mapper.calibrate(hand, measured)
        target = mapper.update(hand, True, measured)
        np.testing.assert_allclose(target.position, measured.position, atol=1e-14)
        self.assertLess(angle_between(target.quaternion, measured.quaternion), 1e-12)

    def test_recalibrated_targets_are_invariant_to_arbitrary_session_rigid_change(self):
        generator = np.random.default_rng(37)
        for reflected in (False, True):
            for _ in range(12):
                with self.subTest(reflected=reflected):
                    convention = np.diag([1, 1, -1]) if reflected else np.eye(3)
                    u0 = quat_to_matrix(euler_to_quat(generator.uniform(-2.5, 2.5, 3)))
                    u1 = u0 @ quat_to_matrix(euler_to_quat([.12, -.03, .08]))
                    change = quat_to_matrix(euler_to_quat(generator.uniform(-3, 3, 3)))
                    offset = generator.uniform(-10, 10, 3)
                    p0 = generator.uniform(-1, 1, 3)
                    p1 = p0 + np.array([.04, -.02, .03])
                    measured = pose([.4, .2, .6], [.3, -.2, -.8])
                    outputs = []
                    for q, t in ((np.eye(3), np.zeros(3)), (change, offset)):
                        mapper = SessionMapper(axis_convention=convention, scale=.4,
                                               rotation_deadband_deg=0, rotation_alpha=1)
                        start, end = xr(q @ p0 + t, q @ u0), xr(q @ p1 + t, q @ u1)
                        mapper.calibrate(start, measured)
                        mapper.update(start, True, measured)
                        outputs.append(mapper.update(end, True, measured))
                    np.testing.assert_allclose(outputs[0].position, outputs[1].position, atol=2e-14)
                    self.assertLess(angle_between(outputs[0].quaternion, outputs[1].quaternion), 2e-12)

    def test_reference_axes_remain_frozen_and_grip_can_reanchor_without_recalibration(self):
        mapper = SessionMapper(rotation_alpha=1, rotation_deadband_deg=0)
        start = xr([0, 0, 0], np.eye(3))
        mapper.calibrate(start, pose())
        axis_map = mapper.rotation
        mapper.update(start, True, pose())
        mapper.update(xr([.03, 0, 0], quat_to_matrix(euler_to_quat([0, 0, .4]))), True, pose())
        np.testing.assert_allclose(mapper.rotation, axis_map)
        self.assertEqual(mapper.generation, 1)
        mapper.release()
        self.assertTrue(mapper.calibrated)
        new_measured = pose([.1, .2, .3], [1, -.2, .3])
        target = mapper.update(xr([40, -12, 5], np.eye(3)), True, new_measured)
        np.testing.assert_allclose(target.position, new_measured.position)
        self.assertLess(angle_between(target.quaternion, new_measured.quaternion), 1e-12)
        self.assertEqual(mapper.generation, 1)
        mapper.invalidate()
        self.assertFalse(mapper.calibrated)
        self.assertFalse(mapper.active)
        self.assertEqual(mapper.generation, 1)
        self.assertIsNone(mapper.update(start, True, pose()))

    def test_trigger_while_grip_active_does_not_change_existing_mapping(self):
        mapper = SessionMapper()
        hand = xr([0, 0, 0], np.eye(3))
        mapper.calibrate(hand, pose())
        mapper.update(hand, True, pose())
        original = mapper.rotation
        with self.assertRaises(ValueError):
            mapper.calibrate(xr([1, 2, 3], np.eye(3)), pose([2, 3, 4]))
        self.assertEqual(mapper.generation, 1)
        np.testing.assert_allclose(mapper.rotation, original)

    def test_position_scale_and_default_local_axis_convention(self):
        mapper = SessionMapper(scale=.2)
        start = xr([0, 0, 0], np.eye(3))
        mapper.calibrate(start, pose())
        mapper.update(start, True, pose())
        target = mapper.update(xr([.1, 0, -.2], np.eye(3)), True, pose())
        np.testing.assert_allclose(target.position, [.02, 0, .04])


class ReachabilityTests(unittest.TestCase):
    def make_planner(self, ik, **config):
        planner = ReachabilityPlanner(ik, [-360] * 6, [360] * 6, config)
        planner.reset(pose(), np.zeros(6))
        return planner

    def test_no_solution_backtracks_then_holds_without_committing_a_target(self):
        seeds = []
        def ik(target, seed):
            seeds.append(seed.copy())
            return None
        planner = self.make_planner(ik, ik_backtrack_steps=3)
        result = planner.plan(pose([.01, 0, 0]), pose(), np.zeros(6), .02)
        self.assertFalse(result.accepted)
        self.assertEqual(result.status, "ik_no_solution")
        self.assertEqual(result.attempts, 4)
        self.assertEqual(len(seeds), 4)
        np.testing.assert_array_equal(planner.last_joint_deg, np.zeros(6))
        np.testing.assert_array_equal(planner.last_pose.position, np.zeros(3))
        self.assertTrue(all(np.array_equal(seed, np.zeros(6)) for seed in seeds))

    def test_geometric_failure_shrinks_and_accepts_the_feasible_small_step(self):
        candidates = []
        def ik(target, seed):
            candidates.append(float(target.position[0]))
            if target.position[0] > .0004:
                return None
            return np.r_[target.position[0] * 1000, np.zeros(5)]
        planner = self.make_planner(ik)
        result = planner.plan(pose([.01, 0, 0]), pose(), np.zeros(6), .02)
        self.assertTrue(result.accepted)
        self.assertEqual(result.status, "backtracked")
        self.assertEqual(result.attempts, 2)
        self.assertAlmostEqual(result.pose.position[0], .0003)
        self.assertAlmostEqual(result.joint_deg[0], .3)
        self.assertLess(candidates[1], candidates[0])
        np.testing.assert_allclose(planner.last_joint_deg, result.joint_deg)

    def test_joint_step_constraints_shrink_cartesian_step_instead_of_clipping_joints(self):
        planner = self.make_planner(lambda target, seed: np.r_[target.position[0] * 2000,
                                                               target.position[0] * 1000, np.zeros(4)])
        result = planner.plan(pose([.01, 0, 0]), pose(), np.zeros(6), .02)
        self.assertTrue(result.accepted)
        self.assertEqual(result.attempts, 3)
        self.assertAlmostEqual(result.pose.position[0], .00015)
        np.testing.assert_allclose(result.joint_deg[:2], [.3, .15])

    def test_joint_branch_jump_and_joint_limit_do_not_pass(self):
        for candidate, status in (([180, 0, 0, 0, 0, 0], "joint_step_limit"),
                                  ([400, 0, 0, 0, 0, 0], "joint_limit")):
            with self.subTest(candidate=candidate):
                planner = self.make_planner(lambda target, seed: candidate)
                result = planner.plan(pose([.01, 0, 0]), pose(), np.zeros(6), .02)
                self.assertFalse(result.accepted)
                self.assertEqual(result.status, status)
                np.testing.assert_array_equal(planner.last_joint_deg, np.zeros(6))

    def test_feedback_tracking_bound_is_separate_from_command_step(self):
        planner = self.make_planner(lambda target, seed: [.3, 0, 0, 0, 0, 0])
        planner.reset(pose(), [.3, 0, 0, 0, 0, 0])
        result = planner.plan(pose([.01, 0, 0]), pose(), [-.3, 0, 0, 0, 0, 0], .02)
        self.assertTrue(result.accepted)
        np.testing.assert_allclose(result.joint_deg, [.3, 0, 0, 0, 0, 0])
        guarded = self.make_planner(lambda target, seed: [.3, 0, 0, 0, 0, 0],
                                    max_joint_tracking_error_deg=.5)
        guarded.reset(pose(), [.3, 0, 0, 0, 0, 0])
        result = guarded.plan(pose([.01, 0, 0]), pose(), [-.3, 0, 0, 0, 0, 0], .02)
        self.assertFalse(result.accepted)
        self.assertEqual(result.status, "joint_tracking_error")

    def test_workspace_backtracking_never_accepts_a_point_outside(self):
        planner = self.make_planner(lambda target, seed: np.zeros(6),
                                    workspace={"x": {"min": -.1, "max": .1}})
        measured = pose([.0999, 0, 0])
        planner.reset(measured, np.zeros(6))
        result = planner.plan(pose([.1099, 0, 0]), measured, np.zeros(6), .02)
        self.assertTrue(result.accepted)
        self.assertGreater(result.attempts, 1)
        self.assertLessEqual(result.pose.position[0], .1)

    def test_control_delay_does_not_allow_a_larger_step(self):
        planner = self.make_planner(lambda target, seed: np.zeros(6))
        result = planner.plan(pose([.02, 0, 0]), pose(), np.zeros(6), 5.0)
        self.assertTrue(result.accepted)
        self.assertLessEqual(np.linalg.norm(result.pose.position), .03 / 50 + 1e-12)

    def test_cartesian_commands_continue_from_last_command_with_lagging_feedback(self):
        planner = self.make_planner(lambda target, seed: np.zeros(6))
        requested = pose([.02, 0, 0])
        first = planner.plan(requested, pose(), np.zeros(6), .02)
        second = planner.plan(requested, pose(), np.zeros(6), .02)
        np.testing.assert_allclose(second.pose.position, first.pose.position * 2)

    def test_large_tracking_error_and_requested_lead_hold_before_ik(self):
        def no_call(target, seed):
            self.fail("IK must not be called for a precondition failure")
        planner = self.make_planner(no_call, max_joint_tracking_error_deg=1)
        result = planner.plan(pose([.01, 0, 0]), pose(), [2, 0, 0, 0, 0, 0], .02)
        self.assertEqual(result.status, "joint_tracking_error")
        for requested, status in ((pose([.1, 0, 0]), "position_lead_limit"),
                                  (pose(euler=[1, 0, 0]), "orientation_lead_limit")):
            result = planner.plan(requested, pose(), np.zeros(6), .02)
            self.assertFalse(result.accepted)
            self.assertEqual(result.status, status)

    def test_ik_errors_are_faults_and_are_not_retried_as_geometric_failures(self):
        calls = []
        def fail(target, seed):
            calls.append(1)
            raise RuntimeError("algorithm configuration is invalid")
        planner = self.make_planner(fail)
        with self.assertRaisesRegex(RuntimeError, "configuration"):
            planner.plan(pose([.01, 0, 0]), pose(), np.zeros(6), .02)
        self.assertEqual(len(calls), 1)
        np.testing.assert_array_equal(planner.last_joint_deg, np.zeros(6))

    def test_invalid_dt_and_invalid_ik_output_do_not_change_last_command(self):
        planner = self.make_planner(lambda target, seed: [np.nan] * 6)
        for dt in (0, -1, np.nan, np.inf):
            with self.subTest(dt=dt), self.assertRaises(ValueError):
                planner.plan(pose([.01, 0, 0]), pose(), np.zeros(6), dt)
        with self.assertRaises(ValueError):
            planner.plan(pose([.01, 0, 0]), pose(), np.zeros(6), .02)
        np.testing.assert_array_equal(planner.last_joint_deg, np.zeros(6))


if __name__ == "__main__":
    unittest.main()
