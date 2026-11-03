"""Trajectory progression with lagging feedback and independent Cartesian caps."""
import unittest

import numpy as np

from teleop_toolkit.math3d import Pose, angle_between, euler_to_quat, quat_to_euler
from teleop_toolkit.planner import ReachabilityPlanner


def measured(joints):
    joints = np.asarray(joints)
    return Pose(joints[:3] / 100.0, euler_to_quat(np.deg2rad(joints[3:])))


def inverse(target, seed):
    return np.r_[target.position * 100.0, np.rad2deg(quat_to_euler(target.quaternion))]


class CommandTrajectoryTests(unittest.TestCase):
    def planner(self, *, live=True, ik=inverse, **overrides):
        config = dict(max_linear_speed_m_s=.005, max_angular_speed_deg_s=2,
                      max_joint_velocity_deg_s=2, max_joint_step_deg=.04,
                      max_joint_tracking_error_deg=1, max_position_lead_m=.05,
                      max_orientation_lead_deg=20, control_rate_hz=50,
                      ik_backtrack_steps=5)
        config.update(overrides)
        planner = ReachabilityPlanner(ik, [-10] * 6, [10] * 6, config,
                                      enforce_feedback_lead=live)
        planner.reset(measured(np.zeros(6)), np.zeros(6))
        return planner

    def test_commands_accumulate_with_lagging_feedback_but_each_command_is_bounded(self):
        planner = self.planner()
        feedback = np.zeros(6)
        requested = Pose(np.array([.01, 0, 0]), euler_to_quat([0, 0, 0]))
        commands = [feedback.copy()]
        positions = []
        for _ in range(10):
            result = planner.plan(requested, measured(feedback), feedback, .02)
            self.assertTrue(result.accepted)
            commands.append(result.joint_deg)
            positions.append(result.pose.position[0])
        np.testing.assert_allclose(positions, np.arange(1, 11) * .0001, atol=1e-14)
        self.assertLessEqual(np.abs(np.diff(commands, axis=0)).max(), .04 + 1e-9)
        self.assertGreater(commands[-1][0] - feedback[0], .04)
        self.assertLess(commands[-1][0] - feedback[0], 1)

    def test_stuck_feedback_stops_at_tracking_bound_without_committing_rejected_target(self):
        planner = self.planner(max_joint_tracking_error_deg=.12)
        requested = Pose(np.array([.01, 0, 0]), euler_to_quat([0, 0, 0]))
        accepted = []
        for _ in range(100):
            previous_pose = planner.last_pose
            previous_joint = planner.last_joint_deg.copy()
            result = planner.plan(requested, measured(np.zeros(6)), np.zeros(6), .02)
            if not result.accepted:
                self.assertEqual(result.status, "joint_tracking_error")
                np.testing.assert_array_equal(planner.last_joint_deg, previous_joint)
                np.testing.assert_array_equal(planner.last_pose.position, previous_pose.position)
                break
            accepted.append(result.joint_deg[0])
        else:
            self.fail("static feedback must eventually hit the live tracking bound")
        self.assertGreater(max(accepted), .04)
        self.assertLessEqual(max(accepted), .12 + 1e-9)

    def test_new_candidate_tracking_bound_can_backtrack_without_using_per_step_as_feedback_bound(self):
        planner = self.planner(max_linear_speed_m_s=.02, max_joint_tracking_error_deg=.1)
        actual = np.array([-.08, 0, 0, 0, 0, 0])
        requested = Pose(np.array([.01, 0, 0]), euler_to_quat([0, 0, 0]))
        result = planner.plan(requested, measured(actual), actual, .02)
        self.assertTrue(result.accepted)
        self.assertEqual(result.status, "backtracked")
        self.assertAlmostEqual(result.scale, .5)
        self.assertLessEqual(np.abs(result.joint_deg).max(), .04 + 1e-9)
        self.assertGreater(np.abs(result.joint_deg - actual).max(), .04)
        self.assertLessEqual(np.abs(result.joint_deg - actual).max(), .1 + 1e-9)

    def test_rotation_limiting_does_not_reduce_translation_step(self):
        planner = self.planner()
        requested = Pose(np.array([.01, 0, 0]), euler_to_quat(np.deg2rad([18, 0, 0])))
        result = planner.plan(requested, measured(np.zeros(6)), np.zeros(6), .02)
        self.assertTrue(result.accepted)
        self.assertEqual(result.attempts, 1)
        self.assertAlmostEqual(result.pose.position[0], .005 * .02)
        self.assertAlmostEqual(np.rad2deg(angle_between(result.pose.quaternion, [1, 0, 0, 0])), 2 * .02)

    def test_preview_virtual_trajectory_does_not_require_stationary_hardware_to_follow(self):
        planner = self.planner(live=False, max_joint_tracking_error_deg=.015,
                               max_position_lead_m=.0003, max_orientation_lead_deg=.01)
        requested = Pose(np.array([.01, 0, 0]), euler_to_quat(np.deg2rad([2, 0, 0])))
        commands = []
        for _ in range(10):
            result = planner.plan(requested, measured(np.zeros(6)), np.zeros(6), .02)
            self.assertTrue(result.accepted)
            commands.append(result.joint_deg)
        self.assertGreater(abs(commands[-1][0]), .015)
        self.assertGreater(np.linalg.norm(result.pose.position), .0003)
        self.assertLessEqual(np.abs(np.diff(commands, axis=0)).max(), .04 + 1e-9)

    def test_joint_limit_margin_rejects_ik_targets_inside_hard_but_outside_soft_limit(self):
        planner = self.planner(joint_limit_margin_deg=2, max_position_lead_m=.2,
                               max_joint_tracking_error_deg=10)
        current = np.zeros(6)
        measured_pose = measured(current)
        outside_soft = Pose(np.array([.09, 0, 0]), euler_to_quat([0, 0, 0]))
        inside_soft = Pose(np.array([.07, 0, 0]), euler_to_quat([0, 0, 0]))
        self.assertEqual(planner._candidate_solution(outside_soft, measured_pose, current, 20)[0],
                         "joint_limit")
        status, solution = planner._candidate_solution(inside_soft, measured_pose, current, 20)
        self.assertEqual(status, "accepted")
        self.assertLessEqual(np.max(np.abs(solution)), 8)

    def test_ik_seed_follows_accepted_command_and_at_target_does_not_snap_to_feedback(self):
        seeds = []

        def ik(target, seed):
            seeds.append(seed.copy())
            return inverse(target, seed)

        planner = self.planner(ik=ik)
        request = Pose(np.array([.01, 0, 0]), euler_to_quat([0, 0, 0]))
        first = planner.plan(request, measured(np.zeros(6)), np.zeros(6), .02)
        second = planner.plan(request, measured(np.zeros(6)), np.zeros(6), .02)
        np.testing.assert_allclose(seeds[1], first.joint_deg)
        calls = len(seeds)
        held = planner.plan(second.pose, measured(np.zeros(6)), np.zeros(6), .02)
        self.assertEqual(held.status, "at_target")
        self.assertEqual(len(seeds), calls)
        np.testing.assert_allclose(held.joint_deg, second.joint_deg)
        self.assertGreater(held.joint_deg[0], 0)

    def test_reset_clears_previous_command_trajectory(self):
        planner = self.planner()
        request = Pose(np.array([.01, 0, 0]), euler_to_quat([0, 0, 0]))
        for _ in range(10):
            self.assertTrue(planner.plan(request, measured(np.zeros(6)), np.zeros(6), .02).accepted)
        actual = np.array([.03, 0, 0, 0, 0, 0])
        planner.reset(measured(actual), actual)
        result = planner.plan(measured(actual), measured(actual), actual, .02)
        self.assertTrue(result.accepted)
        np.testing.assert_array_equal(result.joint_deg, actual)
        np.testing.assert_array_equal(result.pose.position, measured(actual).position)

    def test_geometric_failure_after_progress_does_not_advance_command_state(self):
        feasible = [True]

        def ik(target, seed):
            return inverse(target, seed) if feasible[0] else None

        planner = self.planner(ik=ik)
        request = Pose(np.array([.01, 0, 0]), euler_to_quat([0, 0, 0]))
        accepted = planner.plan(request, measured(np.zeros(6)), np.zeros(6), .02)
        feasible[0] = False
        result = planner.plan(request, measured(np.zeros(6)), np.zeros(6), .02)
        self.assertFalse(result.accepted)
        self.assertEqual(result.status, "ik_no_solution")
        np.testing.assert_array_equal(planner.last_joint_deg, accepted.joint_deg)
        np.testing.assert_array_equal(planner.last_pose.position, accepted.pose.position)


if __name__ == "__main__":
    unittest.main()
