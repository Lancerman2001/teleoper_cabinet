"""Fine-mode arbitration and motion limits with synthetic kinematics only."""
import math
import unittest

import numpy as np

from teleop_toolkit.fine_control import (FineIntent, FinePlanner,
    select_dominant_axis, select_stick_axes, velocity_command)
from teleop_toolkit.math3d import Pose, euler_to_quat, quat_to_euler
from teleop_toolkit.planner import ReachabilityPlanner


class StickSelectionTests(unittest.TestCase):
    def test_right_diagonal_uses_strict_largest_component(self):
        intent = select_stick_axes((-.8, .4), (0, 0), deadzone=0, response_exponent=1)
        self.assertEqual(intent, (FineIntent("right_x", -.8),))
        switched = select_stick_axes((-.4, .8), (0, 0), deadzone=0,
            response_exponent=1, previous_axes=("right_x",))
        self.assertEqual(switched, (FineIntent("right_y", .8),))

    def test_each_stick_has_one_winner_and_both_sticks_may_contribute(self):
        result = select_stick_axes((.3, .9), (-.8, .6), deadzone=0, response_exponent=1)
        self.assertEqual(result, (FineIntent("right_y", .9), FineIntent("left_x", -.8)))

    def test_tie_stable_but_larger_axis_always_wins(self):
        result = select_stick_axes((.8, -.8), (.2, .2), previous_axes=("right_y", "left_y"))
        self.assertEqual(tuple(i.axis for i in result), ("right_y", "left_y"))
        result = select_stick_axes((.8001, -.8), (0, 0), previous_axes=("right_y",))
        self.assertEqual(result[0].axis, "right_x")

    def test_neutral_deadzone_response_and_hardware_sign(self):
        self.assertEqual(select_stick_axes((.15, -.15), (0, 0)), ())
        value = select_stick_axes((.575, 0), (0, 0))[0].value
        self.assertAlmostEqual(value, .25)
        value = select_stick_axes((1, 0), (0, 0), axis_signs={"right_x": -1})[0].value
        self.assertEqual(value, -1)

    def test_global_selector_and_allowed_subset(self):
        result = select_dominant_axis((.7, .2), (-.9, .1))
        self.assertEqual(result.axis, "left_x")
        self.assertEqual(select_dominant_axis((.7, .2), (-.9, .1),
                         allowed_axes=("right_y",)).axis, "right_y")
        self.assertEqual(select_dominant_axis((1, 1), (1, 1), allowed_axes=()), FineIntent(None))

    def test_invalid_values_are_not_treated_as_zero(self):
        for pair in ((float("nan"), 0), (float("inf"), 0), (1.01, 0),
                     (True, False), (True, .1), (0,), ("0", "1")):
            with self.subTest(pair=pair), self.assertRaises(ValueError):
                select_stick_axes(pair, (0, 0))
        for options in ({"deadzone": 1}, {"deadzone": True}, {"response_exponent": 0},
                        {"axis_signs": {"right_x": 0}}, {"axis_signs": {"left_y": True}},
                        {"axis_signs": {"unknown": 1}}, {"previous_axes": ("unknown",)}):
            with self.subTest(options=options), self.assertRaises(ValueError):
                select_stick_axes((0, 0), (0, 0), **options)

    def test_world_and_tool_directions_use_measured_robot_pose(self):
        measured = Pose(np.zeros(3), euler_to_quat([math.pi / 2, 0, 0]))
        front, roll = velocity_command(FineIntent("right_y", 1), measured)
        np.testing.assert_allclose(front, [0, -.005, 0], atol=1e-12)
        self.assertEqual(roll, 0)
        sideways, _ = velocity_command(FineIntent("left_x", -1), measured)
        np.testing.assert_allclose(sideways, [0, 0, .005], atol=1e-12)
        upward, _ = velocity_command(FineIntent("left_y", 1), measured)
        np.testing.assert_allclose(upward, [0, 0, .005], atol=1e-12)
        _, roll = velocity_command(FineIntent("right_x", -1), measured)
        self.assertEqual(roll, 3)

    def test_combined_translation_has_one_total_speed_cap(self):
        measured = Pose(np.zeros(3), np.array([1, 0, 0, 0]))
        velocity, _ = velocity_command((FineIntent("right_y", 1),
                                       FineIntent("left_x", -1)), measured)
        self.assertAlmostEqual(np.linalg.norm(velocity), .005)
        np.testing.assert_allclose(velocity, [0, .005 / math.sqrt(2), .005 / math.sqrt(2)])
        coincident, _ = velocity_command((FineIntent("right_y", 1),
                                         FineIntent("left_y", 1)), measured)
        np.testing.assert_allclose(coincident, [0, 0, .005])

    def test_world_up_can_be_expressed_in_a_rotated_work_frame(self):
        measured = Pose(np.zeros(3), np.array([1., 0., 0., 0.]))
        velocity, _ = velocity_command(FineIntent("left_y", 1), measured,
                                      world_up_in_work=(0., 1., 0.))
        np.testing.assert_allclose(velocity, [0., .005, 0.])

    def test_world_up_rejects_invalid_or_nonunit_vectors(self):
        measured = Pose(np.zeros(3), np.array([1., 0., 0., 0.]))
        for up in ((0., 0., 0.), (0., 0., 2.), (True, 0., 0.),
                   (float("nan"), 0., 1.), (0., 1.)):
            with self.subTest(up=up), self.assertRaises(ValueError):
                velocity_command(FineIntent("left_y", 1), measured, world_up_in_work=up)


class FinePlannerTests(unittest.TestCase):
    def setUp(self):
        self.ik_calls = []
        self.fk_calls = []
        self.config = dict(max_linear_speed_m_s=.02, max_angular_speed_deg_s=6,
            max_joint_velocity_deg_s=20, max_joint_step_deg=.4,
            max_joint_tracking_error_deg=5, max_position_lead_m=.05,
            max_orientation_lead_deg=20, control_rate_hz=50, ik_backtrack_steps=5,
            intent_policy="bounded", workspace={axis: {"min": -1, "max": 1} for axis in "xyz"})

    def fk(self, joints):
        q = np.asarray(joints)
        self.fk_calls.append(q.copy())
        return Pose(q[:3] / 1000, euler_to_quat(np.deg2rad(q[3:])))

    def ik(self, pose, seed):
        self.ik_calls.append((pose, seed.copy()))
        return np.r_[pose.position * 1000, np.rad2deg(quat_to_euler(pose.quaternion))]

    def make(self, joints=None, fk=None, **options):
        q = np.zeros(6) if joints is None else np.asarray(joints, dtype=float)
        p = ReachabilityPlanner(self.ik, [-180] * 6, [180] * 6, self.config)
        function = self.fk if fk is None else fk
        measured = function(q).normalized()
        p.reset(measured, q)
        return p, FinePlanner(p, function, **options), measured, q

    def test_pure_rotation_changes_only_j6_and_does_not_call_ik(self):
        p, fine, measured, q = self.make()
        result = fine.plan(FineIntent("right_x", 1), measured, q, .02)
        self.assertTrue(result.accepted)
        np.testing.assert_allclose(result.joint_deg, [0, 0, 0, 0, 0, -.06])
        np.testing.assert_allclose(result.pose.position, measured.position)
        np.testing.assert_allclose(p.last_joint_deg, result.joint_deg)
        self.assertEqual(self.ik_calls, [])

    def test_dt_is_capped_and_hardware_mapping_left_is_positive_j6(self):
        _, fine, measured, q = self.make()
        result = fine.plan(FineIntent("right_x", -1), measured, q, 2)
        self.assertTrue(result.accepted)
        self.assertAlmostEqual(result.joint_deg[5], .06)

    def test_j6_speed_uses_last_joint_fk_not_nominal_cartesian_goal(self):
        p, fine, measured, q = self.make()
        # A preceding IK target can be close to, but not exactly, its FK.
        p.last_pose = Pose(np.array([.0002, 0., 0.]), euler_to_quat([0., 0., .002]))
        result = fine.plan(FineIntent("right_x", -1), measured, q, .02)
        self.assertTrue(result.accepted)
        self.assertAlmostEqual(result.joint_deg[5], .06)
        np.testing.assert_allclose(result.pose.position, measured.position)

    def test_planner_world_up_uses_explicit_work_frame_direction(self):
        _, fine, measured, q = self.make(world_up_in_work=(0., 1., 0.))
        result = fine.plan(FineIntent("left_y", 1), measured, q, .02)
        self.assertTrue(result.accepted)
        np.testing.assert_allclose(result.pose.position, [0., .0001, 0.])

    def test_translation_follows_tool_axis_and_preserves_orientation(self):
        _, fine, measured, q = self.make([0, 0, 0, 90, 0, 0])
        result = fine.plan(FineIntent("right_y", 1), measured, q, .02)
        self.assertTrue(result.accepted)
        np.testing.assert_allclose(result.pose.position, [0, -.0001, 0], atol=1e-12)
        np.testing.assert_allclose(result.pose.quaternion, measured.quaternion)
        self.assertEqual(len(self.ik_calls), 1)

    def test_sideways_uses_positive_tool_y_when_left_is_selected(self):
        _, fine, measured, q = self.make([0, 0, 0, 90, 0, 0])
        result = fine.plan(FineIntent("left_x", -1), measured, q, .02)
        self.assertTrue(result.accepted)
        np.testing.assert_allclose(result.pose.position, [0, 0, .0001], atol=1e-12)

    def test_both_sticks_create_one_combined_cartesian_plan(self):
        _, fine, measured, q = self.make()
        result = fine.plan((FineIntent("right_y", 1), FineIntent("left_x", -1)), measured, q, .02)
        self.assertTrue(result.accepted)
        self.assertAlmostEqual(np.linalg.norm(result.pose.position), .0001)
        self.assertEqual(len(self.ik_calls), 1)

    def test_roll_and_left_translation_use_unified_ik(self):
        _, fine, measured, q = self.make()
        result = fine.plan((FineIntent("right_x", 1), FineIntent("left_x", -1)), measured, q, .02)
        self.assertTrue(result.accepted)
        self.assertEqual(len(self.ik_calls), 1)
        np.testing.assert_allclose(result.pose.position, [0, .0001, 0])
        self.assertAlmostEqual(result.joint_deg[5], -.06)

    def test_actual_ik_fk_linear_speed_is_checked_and_rejection_does_not_commit(self):
        p, fine, measured, q = self.make()
        def imprecise_ik(pose, seed):
            result = self.ik(pose, seed)
            result[0] += .2  # 0.2mm error, within ordinary joint step bound.
            return result
        p.ik = imprecise_ik
        result = fine.plan(FineIntent("left_y", 1), measured, q, .02)
        self.assertFalse(result.accepted)
        self.assertEqual(result.status, "linear_speed_limit")
        np.testing.assert_allclose(p.last_joint_deg, q)
        np.testing.assert_allclose(p.last_pose.position, measured.position)

    def test_small_forward_ik_residual_backtracks_without_relaxing_actual_speed(self):
        p, fine, measured, q = self.make()
        calls = []
        def slight_forward_error(pose, seed):
            calls.append(pose)
            result = self.ik(pose, seed)
            result[2] += .005  # Same-direction 5um FK residual.
            return result
        p.ik = slight_forward_error
        result = fine.plan(FineIntent("left_y", 1), measured, q, .02)
        self.assertTrue(result.accepted)
        self.assertEqual(result.status, "backtracked")
        self.assertEqual(len(calls), 2)
        self.assertEqual(result.attempts, 2)
        self.assertAlmostEqual(calls[0].position[2], .0001)
        self.assertAlmostEqual(calls[1].position[2], .00005)
        self.assertAlmostEqual(result.pose.position[2], .000055)
        self.assertLessEqual(np.linalg.norm(result.pose.position-measured.position), .005*.02)
        np.testing.assert_allclose(p.last_pose.position, self.fk(p.last_joint_deg).position)
        np.testing.assert_allclose(p.last_joint_deg, result.joint_deg)
        self.assertEqual(p.backtracks, 5)

    def test_post_fk_backtracks_share_one_ik_budget_and_restore_planner_policy(self):
        self.config["pose_progress_policy"] = "independent"
        p, fine, measured, q = self.make()
        calls = []
        def delayed_bad_fk(pose, seed):
            calls.append(pose)
            if len(calls) <= 2:
                return None
            result = self.ik(pose, seed)
            result[0] += .2  # Every successful IK still fails actual speed.
            return result
        p.ik = delayed_bad_fk
        result = fine.plan(FineIntent("left_y", 1), measured, q, .02)
        self.assertFalse(result.accepted)
        self.assertEqual(result.status, "linear_speed_limit")
        self.assertEqual(len(calls), 6)
        self.assertEqual(result.attempts, 6)
        self.assertEqual(p.backtracks, 5)
        self.assertEqual(p.pose_progress_policy, "independent")
        np.testing.assert_allclose(p.last_joint_deg, q)
        np.testing.assert_allclose(p.last_pose.position, measured.position)

    def test_pure_translation_also_checks_actual_fk_angular_speed(self):
        p, fine, measured, q = self.make()
        def imprecise_ik(pose, seed):
            result = self.ik(pose, seed)
            result[5] += .2
            return result
        p.ik = imprecise_ik
        result = fine.plan(FineIntent("left_y", 1), measured, q, .02)
        self.assertFalse(result.accepted)
        self.assertEqual(result.status, "angular_speed_limit")
        np.testing.assert_allclose(p.last_joint_deg, q)
        np.testing.assert_allclose(p.last_pose.quaternion, measured.quaternion)

    def test_accepted_cartesian_command_commits_fk_pose_with_the_joint_target(self):
        p, fine, measured, q = self.make()
        def slight_error_ik(pose, seed):
            result = self.ik(pose, seed)
            result[0] += .01
            return result
        p.ik = slight_error_ik
        result = fine.plan(FineIntent("left_y", .5), measured, q, .02)
        self.assertTrue(result.accepted)
        actual = self.fk(result.joint_deg)
        np.testing.assert_allclose(result.pose.position, actual.position)
        np.testing.assert_allclose(p.last_pose.position, actual.position)

    def test_fk_exception_after_ik_acceptance_restores_planner_before_propagating(self):
        p, fine, measured, q = self.make()
        def raising_fk(joints):
            if np.any(np.asarray(joints) != q):
                raise RuntimeError("synthetic FK fault")
            return self.fk(joints)
        fine.fk = raising_fk
        with self.assertRaisesRegex(RuntimeError, "synthetic FK fault"):
            fine.plan(FineIntent("left_y", 1), measured, q, .02)
        np.testing.assert_allclose(p.last_joint_deg, q)
        np.testing.assert_allclose(p.last_pose.position, measured.position)

    def test_soft_joint_limit_rejects_without_committing(self):
        self.config["joint_limit_margin_deg"] = 10
        p, fine, measured, q = self.make([0, 0, 0, 0, 0, 170])
        result = fine.plan(FineIntent("right_x", -1), measured, q, .02)
        self.assertFalse(result.accepted)
        self.assertEqual(result.status, "joint_limit")
        np.testing.assert_allclose(p.last_joint_deg, q)

    def test_joint_step_is_not_bypassed_by_direct_rotation(self):
        self.config["max_joint_step_deg"] = .01
        _, fine, measured, q = self.make()
        result = fine.plan(FineIntent("right_x", -1), measured, q, .02)
        self.assertTrue(result.accepted)
        self.assertEqual(result.status, "backtracked")
        self.assertLessEqual(result.joint_deg[5], .01)

    def test_current_joint_and_tracking_fail_closed(self):
        p, fine, measured, q = self.make()
        current = q.copy(); current[0] = 181
        result = fine.plan(FineIntent("right_x", 1), measured, current, .02)
        self.assertEqual(result.status, "measured_joint_limit")
        current = q.copy(); current[5] = 6
        result = fine.plan(FineIntent("right_x", 1), self.fk(current), current, .02)
        self.assertEqual(result.status, "joint_tracking_error")
        np.testing.assert_array_equal(p.last_joint_deg, q)

    def test_eccentric_tool_fk_is_still_cartesian_speed_limited(self):
        def offset_fk(q):
            angle = np.deg2rad(q[5])
            return Pose(np.array([.1 * math.cos(angle), .1 * math.sin(angle), 0]),
                        euler_to_quat([0, 0, angle]))
        _, fine, measured, q = self.make(fk=offset_fk)
        result = fine.plan(FineIntent("right_x", -1), measured, q, .02)
        self.assertTrue(result.accepted)
        self.assertEqual(result.status, "backtracked")
        self.assertLessEqual(np.linalg.norm(result.pose.position - measured.position), .005 * .02)

    def test_accumulated_translation_lead_is_bounded(self):
        p, fine, measured, q = self.make()
        p.reset(Pose(np.array([0, .002, 0]), measured.quaternion), [0, 2, 0, 0, 0, 0])
        result = fine.plan(FineIntent("left_x", -1), measured, q, .02)
        self.assertFalse(result.accepted)
        self.assertEqual(result.status, "position_lead_limit")
        np.testing.assert_allclose(p.last_pose.position, [0, .002, 0])

    def test_rotation_lead_is_bounded_even_when_joint_tracking_is_allowed(self):
        p, fine, measured, q = self.make()
        command = q.copy(); command[5] = 2
        p.reset(self.fk(command), command)
        result = fine.plan(FineIntent("right_x", -1), measured, q, .02)
        self.assertFalse(result.accepted)
        self.assertEqual(result.status, "orientation_lead_limit")

    def test_workspace_does_not_project_diagonal_motion_into_a_new_axis(self):
        self.config["workspace"]["x"]["min"] = 0
        p, fine, measured, q = self.make([0, 0, 0, 0, 0, 45])
        result = fine.plan(FineIntent("left_x", -1), measured, q, .02)
        self.assertFalse(result.accepted)
        self.assertEqual(result.status, "workspace_limit")
        self.assertEqual(self.ik_calls, [])
        np.testing.assert_array_equal(p.last_joint_deg, q)

    def test_ik_failure_keeps_one_bounded_search_budget(self):
        p, fine, measured, q = self.make()
        calls = []
        def no_solution(pose, seed):
            calls.append(pose)
            return None
        p.ik = no_solution
        result = fine.plan(FineIntent("left_y", 1), measured, q, .02)
        self.assertFalse(result.accepted)
        self.assertEqual(result.status, "ik_no_solution")
        self.assertEqual(len(calls), p.backtracks + 1)
        np.testing.assert_array_equal(p.last_joint_deg, q)

    def test_neutral_bad_dt_and_same_stick_mixture_never_commit(self):
        p, fine, measured, q = self.make()
        self.assertEqual(fine.plan((), measured, q, .02).status, "fine_stick_neutral")
        for dt in (0, -1, float("inf"), True):
            with self.subTest(dt=dt), self.assertRaises(ValueError):
                fine.plan(FineIntent("right_x", 1), measured, q, dt)
        with self.assertRaises(ValueError):
            fine.plan((FineIntent("right_x", 1), FineIntent("right_y", 1)), measured, q, .02)
        np.testing.assert_array_equal(p.last_joint_deg, q)


if __name__ == "__main__":
    unittest.main()
