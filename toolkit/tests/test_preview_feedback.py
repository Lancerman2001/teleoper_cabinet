"""A stationary dry-run robot is not a failed live tracking response."""
import unittest

import numpy as np

from teleop_toolkit.config import load_config
from teleop_toolkit.math3d import Pose, euler_to_quat
from teleop_toolkit.planner import ReachabilityPlanner
from teleop_toolkit.simulation import SimulatedRobot


class PreviewFeedbackTests(unittest.TestCase):
    def setUp(self):
        self.robot = SimulatedRobot()
        self.state = self.robot.read()
        self.safety = load_config()["safety"]

    def planner(self, live, ik=None, safety=None):
        planner = ReachabilityPlanner(ik or self.robot.solve_ik,
            self.robot.lower_deg, self.robot.upper_deg, safety or self.safety,
            enforce_feedback_lead=live)
        planner.reset(self.state.pose, self.state.joint_deg)
        return planner

    def test_preview_keeps_accepting_small_candidates_beyond_live_position_lead(self):
        requested = Pose(self.state.pose.position + [.06, 0, 0], self.state.pose.quaternion)
        preview = self.planner(False).plan(requested, self.state.pose, self.state.joint_deg, .02)
        live = self.planner(True).plan(requested, self.state.pose, self.state.joint_deg, .02)
        self.assertTrue(preview.accepted)
        self.assertLessEqual(np.linalg.norm(preview.pose.position - self.state.pose.position), .000600001)
        self.assertFalse(live.accepted)
        self.assertEqual(live.status, "position_lead_limit")

    def test_preview_rotation_lead_does_not_mean_the_robot_failed_to_follow(self):
        requested = Pose(self.state.pose.position, euler_to_quat(np.deg2rad([22, 0, 0])))
        preview = self.planner(False).plan(requested, self.state.pose, self.state.joint_deg, .02)
        live = self.planner(True).plan(requested, self.state.pose, self.state.joint_deg, .02)
        self.assertTrue(preview.accepted)
        self.assertFalse(live.accepted)
        self.assertEqual(live.status, "orientation_lead_limit")

    def test_preview_still_rejects_joint_limits(self):
        requested = Pose(self.state.pose.position + [.06, 0, 0], self.state.pose.quaternion)
        result = self.planner(False, ik=lambda pose, seed: np.full(6, 1000)).plan(
            requested, self.state.pose, self.state.joint_deg, .02)
        self.assertFalse(result.accepted)
        self.assertEqual(result.status, "joint_limit")

    def test_preview_still_enforces_workspace_on_candidates(self):
        safety = dict(self.safety, workspace={
            "x": {"min": .349, "max": .35001}, "y": {"min": -.1, "max": .1},
            "z": {"min": .3, "max": .4}})
        requested = Pose(self.state.pose.position + [.06, 0, 0], self.state.pose.quaternion)
        result = self.planner(False, safety=safety).plan(requested, self.state.pose, self.state.joint_deg, .02)
        self.assertFalse(result.accepted)
        self.assertEqual(result.status, "workspace_limit")


if __name__ == "__main__":
    unittest.main()
