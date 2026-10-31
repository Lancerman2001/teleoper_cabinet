"""Offline regression tests for progress that never sacrifices either component."""

import unittest

import numpy as np

from teleop_toolkit.math3d import Pose, angle_between, euler_to_quat, quat_to_euler
from teleop_toolkit.planner import ReachabilityPlanner


def pose(x=0.0, yaw_deg=0.0):
    return Pose(np.array([x, 0.0, 0.0]), euler_to_quat([0.0, 0.0, np.deg2rad(yaw_deg)]))


def joints_for(target, position_gain=100.0, rotation_gain=4.0):
    """A simple invertible model with independent translation and wrist joints."""
    q = np.zeros(6)
    q[0] = target.position[0] * position_gain
    q[5] = np.rad2deg(quat_to_euler(target.quaternion)[2]) * rotation_gain
    return q


class IndependentProgressTests(unittest.TestCase):
    def planner(self, ik=None, **overrides):
        config = dict(pose_progress_policy="independent", intent_policy="bounded",
                      max_linear_speed_m_s=.04, max_angular_speed_deg_s=12,
                      max_joint_step_deg=.32, max_joint_velocity_deg_s=16,
                      max_joint_tracking_error_deg=5, max_position_lead_m=.05,
                      max_orientation_lead_deg=20, control_rate_hz=50,
                      ik_backtrack_steps=5)
        config.update(overrides)
        planner = ReachabilityPlanner(ik or (lambda target, seed: joints_for(target)),
                                      [-178] * 6, [178] * 6, config)
        planner.reset(pose(), np.zeros(6))
        return planner

    def plan(self, planner, target=None, measured=None, current=None, dt=.02):
        return planner.plan(target or pose(.01, 10), measured or pose(),
                            np.zeros(6) if current is None else current, dt)

    def test_wrist_limit_increases_translation_without_losing_rotation(self):
        coupled = self.plan(self.planner(pose_progress_policy="coupled"))
        independent = self.plan(self.planner())
        self.assertAlmostEqual(coupled.scale, .25)
        self.assertEqual(independent.translation_scale, 1)
        self.assertGreater(independent.pose.position[0], coupled.pose.position[0])
        self.assertGreaterEqual(independent.rotation_scale, coupled.scale)
        self.assertAlmostEqual(angle_between(pose().quaternion, independent.pose.quaternion),
                               angle_between(pose().quaternion, coupled.pose.quaternion))
        self.assertEqual(independent.scale, min(independent.translation_scale,
                                                independent.rotation_scale))

    def test_translation_limit_increases_rotation_without_losing_translation(self):
        ik = lambda target, seed: joints_for(target, position_gain=1000, rotation_gain=.1)
        baseline = self.plan(self.planner(ik, pose_progress_policy="coupled"))
        result = self.plan(self.planner(ik))
        self.assertEqual(result.rotation_scale, 1)
        self.assertGreater(angle_between(pose().quaternion, result.pose.quaternion),
                           angle_between(pose().quaternion, baseline.pose.quaternion))
        self.assertGreaterEqual(result.translation_scale, baseline.scale)
        self.assertAlmostEqual(result.pose.position[0], baseline.pose.position[0])

    def test_default_coupled_keeps_legacy_result_and_attempt_count(self):
        explicit = self.planner(pose_progress_policy="coupled")
        default_config = explicit.config.copy()
        default_config.pop("pose_progress_policy")
        implicit = ReachabilityPlanner(explicit.ik, explicit.lower, explicit.upper, default_config)
        implicit.reset(pose(), np.zeros(6))
        for planner in (explicit, implicit):
            result = self.plan(planner)
            self.assertEqual(result.attempts, 3)
            self.assertEqual(result.scale, .25)
            self.assertIsNone(result.translation_scale)
            self.assertIsNone(result.rotation_scale)
        np.testing.assert_array_equal(explicit.last_joint_deg, implicit.last_joint_deg)

    def test_invalid_policy_is_rejected(self):
        for policy in ("position_only", None, True):
            with self.subTest(policy=policy), self.assertRaises(ValueError):
                self.planner(pose_progress_policy=policy)

    def test_no_baseline_means_no_improvement_search_or_commit(self):
        calls = []
        planner = self.planner(lambda target, seed: calls.append(target) or None)
        result = self.plan(planner)
        self.assertFalse(result.accepted)
        self.assertEqual(result.status, "ik_no_solution")
        self.assertEqual(result.attempts, 6)
        self.assertEqual(len(calls), 6)
        np.testing.assert_array_equal(planner.last_joint_deg, np.zeros(6))
        np.testing.assert_array_equal(planner.last_pose.position, np.zeros(3))

    def test_only_final_selection_commits_and_every_ik_uses_original_seed(self):
        calls = []
        planner = self.planner()

        def ik(target, seed):
            np.testing.assert_array_equal(seed, np.zeros(6))
            np.testing.assert_array_equal(planner.last_joint_deg, np.zeros(6))
            np.testing.assert_array_equal(planner.last_pose.position, np.zeros(3))
            calls.append(target)
            return joints_for(target)

        planner.ik = ik
        result = self.plan(planner)
        self.assertGreater(len(calls), 3)
        self.assertEqual(result.attempts, len(calls))
        np.testing.assert_array_equal(planner.last_joint_deg, result.joint_deg)
        np.testing.assert_array_equal(planner.last_pose.position, result.pose.position)
        self.assertAlmostEqual(result.pose.position[0], .0008)

    def test_exception_during_improvement_propagates_without_baseline_commit(self):
        calls = 0

        def ik(target, seed):
            nonlocal calls
            calls += 1
            if calls == 4:
                raise RuntimeError("native IK failure")
            return joints_for(target)

        planner = self.planner(ik)
        with self.assertRaisesRegex(RuntimeError, "native IK failure"):
            self.plan(planner)
        self.assertEqual(calls, 4)
        np.testing.assert_array_equal(planner.last_joint_deg, np.zeros(6))
        np.testing.assert_array_equal(planner.last_pose.position, np.zeros(3))

    def test_failed_improvements_fall_back_to_original_baseline(self):
        def ik(target, seed):
            p = target.position[0] / .0008
            r = np.rad2deg(quat_to_euler(target.quaternion)[2]) / .24
            # Near-identical quaternion interpolation uses normalized lerp.
            if abs(p - r) > 1e-5:
                return None
            return joints_for(target)

        result = self.plan(self.planner(ik))
        self.assertTrue(result.accepted)
        self.assertAlmostEqual(result.translation_scale, .25)
        self.assertAlmostEqual(result.rotation_scale, .25)
        self.assertEqual(result.attempts, 13)  # Three baseline + two (endpoint + four).

    def test_joint_limits_are_rechecked_for_improvements(self):
        def ik(target, seed):
            q = joints_for(target)
            if target.position[0] > .0004:
                q[2] = 179
            return q

        planner = self.planner(ik)
        result = self.plan(planner)
        self.assertTrue(result.accepted)
        self.assertLessEqual(result.pose.position[0], .0004)
        self.assertTrue(np.all(result.joint_deg <= planner.upper))
        self.assertGreaterEqual(result.rotation_scale, .25)

    def test_tracking_limit_is_rechecked_even_when_step_is_feasible(self):
        initial = np.array([4.95, 0, 0, 0, 0, 0.0])

        def ik(target, seed):
            return joints_for(target) + initial

        planner = self.planner(ik)
        planner.reset(pose(), initial)
        result = self.plan(planner)
        self.assertTrue(result.accepted)
        self.assertLessEqual(max(abs(result.joint_deg)), 5 + 1e-9)
        self.assertLess(result.translation_scale, 1)
        self.assertGreaterEqual(result.translation_scale, .25)
        self.assertGreaterEqual(result.rotation_scale, .25)

    def test_workspace_and_feedback_lead_guard_every_candidate(self):
        visited = []
        planner = self.planner(workspace={"x": {"min": -.001, "max": .0005}},
                               max_position_lead_m=.0003, max_orientation_lead_deg=.1)

        def ik(target, seed):
            self.assertTrue(planner.in_workspace(target))
            self.assertLessEqual(np.linalg.norm(target.position), .0003 + 1e-12)
            self.assertLessEqual(np.rad2deg(angle_between(target.quaternion, pose().quaternion)),
                                 .1 + 1e-10)
            visited.append(target)
            return joints_for(target, rotation_gain=10)

        planner.ik = ik
        result = self.plan(planner)
        self.assertTrue(result.accepted)
        self.assertGreater(len(visited), 1)
        self.assertTrue(planner.in_workspace(result.pose))
        self.assertEqual(set(result.intent_limits), {"workspace", "position_lead", "orientation_lead"})

    def test_invalid_feedback_or_previous_command_cannot_be_repaired(self):
        for kind in ("measured_workspace", "previous_workspace", "measured_joint", "tracking"):
            with self.subTest(kind=kind):
                calls = []
                planner = self.planner(lambda target, seed: calls.append(target) or np.zeros(6),
                                       workspace={"x": {"min": -.001, "max": .001}})
                measured, current = pose(), np.zeros(6)
                if kind == "measured_workspace":
                    measured = pose(.002)
                elif kind == "previous_workspace":
                    planner.reset(pose(.002), current)
                elif kind == "measured_joint":
                    current[0] = 179
                else:
                    planner.reset(pose(), [5.01, 0, 0, 0, 0, 0])
                self.assertFalse(self.plan(planner, measured=measured, current=current).accepted)
                self.assertEqual(calls, [])

    def test_velocity_limit_and_delayed_tick_cannot_increase_joint_step(self):
        planner = self.planner(max_joint_step_deg=10, max_joint_velocity_deg_s=2)
        result = self.plan(planner, dt=1)
        self.assertTrue(result.accepted)
        self.assertLessEqual(max(abs(result.joint_deg)), .04 + 1e-9)
        self.assertLessEqual(result.pose.position[0], .0008 + 1e-12)
        self.assertLessEqual(np.rad2deg(angle_between(result.pose.quaternion, pose().quaternion)),
                             .24 + 1e-9)

    def test_zero_translation_zero_rotation_and_at_target(self):
        for target in (pose(0, 10), pose(.01, 0), pose()):
            with self.subTest(target=target.as_dict()):
                result = self.plan(self.planner(), target=target)
                self.assertTrue(result.accepted)
                self.assertTrue(np.isfinite(result.translation_scale))
                self.assertTrue(np.isfinite(result.rotation_scale))
                if target.position[0] == 0:
                    self.assertEqual(result.translation_scale, 1)
                if target.quaternion[3] == 0:
                    self.assertEqual(result.rotation_scale, 1)
                if np.array_equal(target.position, np.zeros(3)) and target.quaternion[3] == 0:
                    self.assertEqual(result.attempts, 0)

    def test_search_count_is_bounded_and_full_baseline_needs_no_search(self):
        calls = []

        def ik(target, seed):
            calls.append(target)
            return joints_for(target)

        planner = self.planner(ik)
        result = self.plan(planner)
        self.assertLessEqual(len(calls), planner.backtracks + 11)
        self.assertEqual(len(calls), result.attempts)
        calls.clear()
        planner = self.planner(lambda target, seed: calls.append(target) or joints_for(target, 1, .1))
        result = self.plan(planner)
        self.assertEqual(result.scale, 1)
        self.assertEqual(result.attempts, 1)
        self.assertEqual(len(calls), 1)

    def test_lagging_feedback_loop_keeps_guards_and_baseline_progress(self):
        planner = self.planner()
        measured_q = np.zeros(6)
        accepted = 0
        for tick in range(200):
            # The actuator follows only 8% of the remaining command each tick.
            measured_q += .08 * (planner.last_joint_deg - measured_q)
            measured = pose(measured_q[0] / 100, measured_q[5] / 4)
            previous_pose = planner.last_pose
            previous_q = planner.last_joint_deg.copy()
            baseline = self.planner(pose_progress_policy="coupled")
            baseline.reset(previous_pose, previous_q)
            goal = pose(.008 + tick * .00001, 15)
            reference = self.plan(baseline, target=goal, measured=measured, current=measured_q)
            result = self.plan(planner, target=goal, measured=measured, current=measured_q)
            self.assertEqual(result.accepted, reference.accepted)
            if not result.accepted:
                continue
            accepted += 1
            self.assertLessEqual(max(abs(result.joint_deg - previous_q)), .32 + 1e-9)
            self.assertLessEqual(max(abs(result.joint_deg - measured_q)), 5 + 1e-9)
            self.assertLessEqual(np.linalg.norm(result.pose.position - measured.position), .05 + 1e-12)
            self.assertLessEqual(np.rad2deg(angle_between(result.pose.quaternion, measured.quaternion)),
                                 20 + 1e-9)
            self.assertGreaterEqual(np.linalg.norm(result.pose.position - previous_pose.position) + 1e-12,
                                    np.linalg.norm(reference.pose.position - previous_pose.position))
            self.assertGreaterEqual(angle_between(result.pose.quaternion, previous_pose.quaternion) + 1e-12,
                                    angle_between(reference.pose.quaternion, previous_pose.quaternion))
        self.assertEqual(accepted, 200)


if __name__ == "__main__":
    unittest.main()
