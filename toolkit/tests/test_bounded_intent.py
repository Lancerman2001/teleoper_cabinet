"""Bound input intent without hiding unsafe feedback, commands, or IK branches."""
import unittest

import numpy as np

from teleop_toolkit.mapping import SessionMapper
from teleop_toolkit.math3d import Pose, angle_between, euler_to_quat, quat_to_euler
from teleop_toolkit.planner import ReachabilityPlanner


ORIGIN = np.array([.3, -.1, .5])


def measured(joints):
    joints = np.asarray(joints, dtype=float)
    return Pose(ORIGIN + joints[:3] / 100.0,
                euler_to_quat(np.deg2rad(joints[3:])))


def inverse(target, seed):
    return np.r_[(target.position - ORIGIN) * 100.0,
                 np.rad2deg(quat_to_euler(target.quaternion))]


def pose(delta=(0, 0, 0), angles_deg=(0, 0, 0)):
    return Pose(ORIGIN + np.asarray(delta), euler_to_quat(np.deg2rad(angles_deg)))


class BoundedIntentTests(unittest.TestCase):
    def planner(self, *, ik=inverse, live=True, **overrides):
        config = dict(intent_policy="bounded", max_linear_speed_m_s=.02,
                      max_angular_speed_deg_s=6, max_joint_velocity_deg_s=8,
                      max_joint_step_deg=.16, max_joint_tracking_error_deg=5,
                      max_position_lead_m=.05, max_orientation_lead_deg=20,
                      control_rate_hz=50, ik_backtrack_steps=5,
                      workspace={axis: {"min": float(ORIGIN[i] - .05),
                                        "max": float(ORIGIN[i] + .05)}
                                 for i, axis in enumerate("xyz")})
        config.update(overrides)
        planner = ReachabilityPlanner(ik, [-180] * 6, [180] * 6, config,
                                      enforce_feedback_lead=live)
        planner.reset(measured(np.zeros(6)), np.zeros(6))
        return planner

    def test_gain_point_eight_large_hand_request_is_bounded_but_hold_policy_rejects(self):
        mapper = SessionMapper(scale=.8, rotation_alpha=1, rotation_deadband_deg=0)
        hand = np.array([.2, .4, -.3, 0, 0, 0, 1.])
        mapper.calibrate(hand, pose())
        mapper.update(hand, True, pose())
        moved = hand.copy()
        moved[0] += .2
        request = mapper.update(moved, True, pose())
        self.assertAlmostEqual(request.position[0] - ORIGIN[0], .16)
        safe = self.planner().plan(request, pose(), np.zeros(6), .02)
        strict = self.planner(intent_policy="hold").plan(request, pose(), np.zeros(6), .02)
        self.assertTrue(safe.accepted)
        self.assertAlmostEqual(safe.pose.position[0] - ORIGIN[0], .0004)
        self.assertIn("workspace", safe.intent_limits)
        self.assertLessEqual(safe.bounded_requested_pose.position[0], ORIGIN[0] + .05)
        self.assertFalse(strict.accepted)
        self.assertEqual(strict.status, "position_lead_limit")
        self.assertIsNone(strict.bounded_requested_pose)
        self.assertEqual(strict.intent_limits, ())

    def test_large_translation_advances_to_boundary_without_latching_or_escaping(self):
        planner = self.planner()
        joints = np.zeros(6)
        previous = measured(joints)
        request = pose([10, 0, 0])
        seen_at_target = False
        for _ in range(160):
            result = planner.plan(request, measured(joints), joints, .02)
            self.assertTrue(result.accepted, result.status)
            self.assertLessEqual(np.linalg.norm(result.pose.position - previous.position), .0004 + 1e-12)
            self.assertLessEqual(np.max(np.abs(result.joint_deg - joints)), .16 + 1e-9)
            self.assertTrue(planner.in_workspace(result.pose))
            self.assertIn("workspace", result.intent_limits)
            self.assertIsNotNone(result.bounded_requested_pose)
            previous, joints = result.pose, result.joint_deg
            seen_at_target |= result.status == "at_target"
        self.assertTrue(seen_at_target)
        self.assertAlmostEqual(result.pose.position[0], ORIGIN[0] + .05)
        self.assertEqual(result.status, "at_target")
        self.assertAlmostEqual(result.bounded_requested_pose.position[0], ORIGIN[0] + .05)
        # Holding beyond a boundary does not require releasing Grip to reverse.
        for _ in range(260):
            result = planner.plan(pose([-10, 0, 0]), measured(joints), joints, .02)
            self.assertTrue(result.accepted, result.status)
            self.assertTrue(planner.in_workspace(result.pose))
            joints = result.joint_deg
        self.assertAlmostEqual(result.pose.position[0], ORIGIN[0] - .05)

    def test_workspace_projection_then_feedback_ball_preserves_both_bounds(self):
        planner = self.planner(max_position_lead_m=.01)
        request = pose([10, 20, 30])
        result = planner.plan(request, pose(), np.zeros(6), .02)
        self.assertTrue(result.accepted)
        self.assertEqual(result.intent_limits, ("workspace", "position_lead"))
        self.assertTrue(planner.in_workspace(result.bounded_requested_pose))
        self.assertAlmostEqual(np.linalg.norm(result.bounded_requested_pose.position - ORIGIN), .01)
        self.assertLessEqual(np.linalg.norm(result.pose.position - ORIGIN), .0004 + 1e-12)
        np.testing.assert_allclose(request.position, ORIGIN + [10, 20, 30])

    def test_large_rotation_remains_continuous_and_each_frame_stays_rate_limited(self):
        planner = self.planner()
        joints = np.zeros(6)
        previous = measured(joints)
        requested = pose(angles_deg=[60, 0, 0])
        for _ in range(200):
            result = planner.plan(requested, measured(joints), joints, .02)
            self.assertTrue(result.accepted, result.status)
            self.assertEqual(result.intent_limits, ("orientation_lead",))
            self.assertLessEqual(angle_between(result.pose.quaternion, previous.quaternion), np.deg2rad(.12) + 1e-12)
            self.assertLessEqual(angle_between(result.bounded_requested_pose.quaternion,
                                              measured(joints).quaternion), np.deg2rad(20) + 1e-12)
            self.assertLessEqual(np.max(np.abs(result.joint_deg - joints)), .16 + 1e-9)
            previous, joints = result.pose, result.joint_deg
        self.assertAlmostEqual(joints[3], 24, places=8)
        strict = self.planner(intent_policy="hold").plan(requested, pose(), np.zeros(6), .02)
        self.assertEqual(strict.status, "orientation_lead_limit")

    def test_bounded_orientation_uses_shortest_rotation_not_euler_component_clips(self):
        planner = self.planner()
        # The current and desired Euler representations straddle the +/-180
        # branch, but the actual request is only a two-degree rotation.
        joints = np.array([0, 0, 0, 0, 0, 179.])
        actual = measured(joints)
        planner.reset(actual, joints)
        # Keep this test on the Cartesian projection without tying it to the
        # deliberately simple fake IK's Euler branch selection.
        planner.ik = lambda target, seed: seed.copy()
        result = planner.plan(pose(angles_deg=[0, 0, -179]), actual, joints, .02)
        self.assertTrue(result.accepted)
        self.assertNotIn("orientation_lead", result.intent_limits)
        self.assertAlmostEqual(np.rad2deg(angle_between(result.bounded_requested_pose.quaternion,
                                                       actual.quaternion)), 2)
        self.assertLessEqual(np.rad2deg(angle_between(result.pose.quaternion, actual.quaternion)), .12 + 1e-8)

    def test_measured_position_outside_workspace_is_not_projected_back_into_safety(self):
        planner = self.planner()
        planner.ik = lambda target, seed: self.fail("Unsafe feedback must be rejected before IK")
        previous = planner.last_pose.position.copy()
        result = planner.plan(pose([10, 0, 0]), pose([.051, 0, 0]), np.zeros(6), .02)
        self.assertFalse(result.accepted)
        self.assertEqual(result.status, "measured_workspace_limit")
        np.testing.assert_array_equal(planner.last_pose.position, previous)

    def test_measured_joint_limit_is_preserved(self):
        planner = self.planner()
        planner.ik = lambda target, seed: self.fail("Joint limit must be rejected before IK")
        result = planner.plan(pose([10, 0, 0]), pose(), [181, 0, 0, 0, 0, 0], .02)
        self.assertFalse(result.accepted)
        self.assertEqual(result.status, "measured_joint_limit")

    def test_last_command_leading_actual_position_still_holds_before_ik(self):
        planner = self.planner(max_joint_tracking_error_deg=100,
            workspace={axis: {"min": float(ORIGIN[i] - .2), "max": float(ORIGIN[i] + .2)}
                       for i, axis in enumerate("xyz")})
        previous = pose([.06, 0, 0])
        planner.reset(previous, inverse(previous, np.zeros(6)))
        planner.ik = lambda target, seed: self.fail("Existing unsafe command lead must be rejected")
        result = planner.plan(pose([10, 0, 0]), pose(), np.zeros(6), .02)
        self.assertFalse(result.accepted)
        self.assertEqual(result.status, "position_lead_limit")
        np.testing.assert_array_equal(planner.last_pose.position, previous.position)

    def test_last_command_leading_actual_orientation_still_holds(self):
        planner = self.planner(max_joint_tracking_error_deg=100)
        previous = pose(angles_deg=[30, 0, 0])
        planner.reset(previous, inverse(previous, np.zeros(6)))
        planner.ik = lambda target, seed: self.fail("Existing unsafe rotation lead must be rejected")
        result = planner.plan(pose(angles_deg=[80, 0, 0]), pose(), np.zeros(6), .02)
        self.assertFalse(result.accepted)
        self.assertEqual(result.status, "orientation_lead_limit")

    def test_real_joint_tracking_error_cannot_be_hidden_by_bounded_input(self):
        planner = self.planner(max_joint_tracking_error_deg=.1)
        actual = np.array([-.2, 0, 0, 0, 0, 0])
        result = planner.plan(pose([10, 0, 0]), measured(actual), actual, .02)
        self.assertFalse(result.accepted)
        self.assertEqual(result.status, "joint_tracking_error")

    def test_candidate_joint_tracking_bound_still_backtracks(self):
        planner = self.planner(max_joint_tracking_error_deg=.1)
        actual = np.array([-.08, 0, 0, 0, 0, 0])
        result = planner.plan(pose([10, 0, 0]), measured(actual), actual, .02)
        self.assertTrue(result.accepted)
        self.assertEqual(result.status, "backtracked")
        self.assertAlmostEqual(result.scale, .5)
        self.assertLessEqual(np.max(np.abs(result.joint_deg - actual)), .1 + 1e-9)
        self.assertIn("workspace", result.intent_limits)

    def test_candidate_cartesian_rotation_guard_cannot_cut_across_forbidden_side(self):
        # At unusually large legal lead settings the shortest path between two
        # permitted rotations can pass through a forbidden rotation. Check the
        # actual candidate, not just its two endpoints.
        planner = self.planner(max_orientation_lead_deg=170,
                              max_angular_speed_deg_s=100,
                              max_joint_tracking_error_deg=1000)
        previous = pose(angles_deg=[0, 0, 170])
        planner.reset(previous, [0, 0, 0, 0, 0, 170])
        planner.ik = lambda target, seed: self.fail("Overleading candidate must not reach IK")
        result = planner.plan(pose(angles_deg=[0, 0, -170]), pose(), np.zeros(6), .02)
        self.assertFalse(result.accepted)
        self.assertEqual(result.status, "orientation_lead_limit")
        np.testing.assert_array_equal(planner.last_pose.quaternion, previous.quaternion)

    def test_infeasible_or_branch_jumping_ik_never_commits_bounded_target(self):
        for ik, status in ((lambda target, seed: None, "ik_no_solution"),
                           (lambda target, seed: np.array([90, 0, 0, 0, 0, 0]), "joint_step_limit"),
                           (lambda target, seed: np.array([200, 0, 0, 0, 0, 0]), "joint_limit")):
            with self.subTest(status=status):
                planner = self.planner(ik=ik)
                result = planner.plan(pose([10, 0, 0]), pose(), np.zeros(6), .02)
                self.assertFalse(result.accepted)
                self.assertEqual(result.status, status)
                self.assertIsNotNone(result.bounded_requested_pose)
                self.assertIn("workspace", result.intent_limits)
                np.testing.assert_array_equal(planner.last_pose.position, ORIGIN)
                np.testing.assert_array_equal(planner.last_joint_deg, np.zeros(6))

    def test_unknown_policy_cannot_silently_disable_intent_guards(self):
        with self.assertRaisesRegex(ValueError, "intent_policy"):
            self.planner(intent_policy="ignore")

    def test_large_intent_stays_two_millimetres_inside_all_hard_boundaries(self):
        planner = self.planner(command_workspace_margin_m=.002)
        joints = np.zeros(6)
        for delta, steps in (([10, 10, 10], 250), ([-10, -10, -10], 450)):
            for _ in range(steps):
                result = planner.plan(pose(delta), measured(joints), joints, .02)
                self.assertTrue(result.accepted, result.status)
                self.assertTrue(planner.in_workspace(result.pose))
                self.assertTrue(np.all(np.abs(result.pose.position - ORIGIN) <= .048 + 1e-12))
                self.assertTrue(np.all(np.abs(result.bounded_requested_pose.position - ORIGIN) <= .048 + 1e-12))
                joints = result.joint_deg
            np.testing.assert_allclose(result.pose.position, ORIGIN + np.sign(delta) * .048,
                                       atol=1e-12)
            self.assertEqual(result.status, "at_target")

    def test_feedback_between_inner_and_hard_box_recovers_inward_at_rate_limit(self):
        planner = self.planner(command_workspace_margin_m=.002,
                               max_position_lead_m=.0005)
        # This is inside the hard +50mm boundary but 1mm beyond the +48mm
        # command boundary. Even an outward raw request must recover inward.
        current = pose([.049, 0, 0])
        joints = inverse(current, np.zeros(6))
        planner.reset(current, joints)
        first = planner.plan(pose([10, 0, 0]), current, joints, .02)
        self.assertTrue(first.accepted)
        self.assertAlmostEqual(first.pose.position[0] - ORIGIN[0], .0486)
        self.assertGreater(first.pose.position[0], ORIGIN[0] + .048)
        self.assertLessEqual(np.linalg.norm(first.pose.position - current.position), .0004 + 1e-12)
        self.assertTrue(planner.in_workspace(first.pose))
        joints = first.joint_deg
        previous = first.pose
        for _ in range(5):
            result = planner.plan(pose([10, 0, 0]), measured(joints), joints, .02)
            self.assertTrue(result.accepted, result.status)
            self.assertLessEqual(result.pose.position[0], previous.position[0] + 1e-12)
            self.assertLessEqual(np.linalg.norm(result.pose.position - previous.position), .0004 + 1e-12)
            self.assertTrue(planner.in_workspace(result.pose))
            previous, joints = result.pose, result.joint_deg
        self.assertAlmostEqual(result.pose.position[0] - ORIGIN[0], .048)

    def test_command_margin_does_not_allow_recovery_from_outside_hard_workspace(self):
        planner = self.planner(command_workspace_margin_m=.002)
        planner.ik = lambda target, seed: self.fail("Hard-outside feedback must not reach IK")
        previous = planner.last_pose.position.copy()
        actual = pose([.05001, 0, 0])
        result = planner.plan(pose(), actual, inverse(actual, np.zeros(6)), .02)
        self.assertFalse(result.accepted)
        self.assertEqual(result.status, "measured_workspace_limit")
        self.assertFalse(planner.in_workspace(actual))
        np.testing.assert_array_equal(planner.last_pose.position, previous)

    def test_command_margin_rejects_invalid_or_consumed_workspace(self):
        for margin in (-.001, True, False, np.nan, np.inf, None, ".002", .05, .051):
            with self.subTest(margin=margin), self.assertRaisesRegex(
                    ValueError, "command_workspace_margin_m"):
                self.planner(command_workspace_margin_m=margin)


if __name__ == "__main__":
    unittest.main()
