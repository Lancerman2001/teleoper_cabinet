"""Synthetic custom-DH algorithm checks; no recorded calibration or device IO."""
import json
from pathlib import Path
import unittest

import numpy as np

from Robotic_Arm.rm_robot_interface import (Algo, rm_dh_t, rm_force_type_e, rm_frame_t,
                                           rm_inverse_kinematics_params_t, rm_robot_arm_model_e)
from teleop_toolkit.math3d import Pose, angle_between, pose_from_controller


class ControllerParameterTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.fixture = json.loads((Path(__file__).parent / "fixtures/controller_dh.json").read_text())

    def algorithm(self, *, factory=False, nonzero_frames=False):
        kwargs = {} if factory else {"arm_dof": 6, "dh": rm_dh_t(**self.fixture["dh"])}
        algo = Algo(rm_robot_arm_model_e.RM_MODEL_RM_63_III_E, rm_force_type_e.RM_MODEL_RM_ISF_E, **kwargs)
        work = [.1, -.02, .03, .1, -.15, .2] if nonzero_frames else [0] * 6
        tool = [0, 0, .08, .05, 0, -.3] if nonzero_frames else [0] * 6
        algo.rm_algo_set_workframe(rm_frame_t(frame_name="CHECK_WORK", pose=work))
        algo.rm_algo_set_toolframe(rm_frame_t(frame_name="CHECK_TOOL", pose=tool))
        algo.rm_algo_set_redundant_parameter_traversal_mode(False)
        return algo

    def test_custom_dh_matches_independent_matrix_fk_in_two_postures(self):
        algo = self.algorithm()
        for sample in self.fixture["samples"]:
            with self.subTest(sample=sample["source"]):
                predicted = pose_from_controller(algo.rm_algo_forward_kinematics(sample["joint_deg"], flag=0))
                reference = pose_from_controller(sample["tcp_pose"])
                # Fixture poses use an independent modified-DH matrix product,
                # not values returned by the SDK under test or a real robot.
                self.assertLess(np.linalg.norm(predicted.position - reference.position), .00001)
                self.assertLess(np.rad2deg(angle_between(predicted.quaternion, reference.quaternion)), .01)

    def test_factory_defaults_do_not_replace_explicit_custom_dh(self):
        sample = self.fixture["samples"][0]
        predicted = pose_from_controller(self.algorithm(factory=True).rm_algo_forward_kinematics(sample["joint_deg"], flag=0))
        measured = pose_from_controller(sample["tcp_pose"])
        self.assertGreater(np.linalg.norm(predicted.position - measured.position), .02)

    def test_seeded_ik_preserves_multiturn_joints_with_work_and_tool_frames(self):
        for nonzero_frames in (False, True):
            algo = self.algorithm(nonzero_frames=nonzero_frames)
            for sample in self.fixture["samples"]:
                with self.subTest(sample=sample["source"], nonzero_frames=nonzero_frames):
                    q = sample["joint_deg"]
                    initial = pose_from_controller(algo.rm_algo_forward_kinematics(q, flag=0))
                    requested = Pose(initial.position + [.0001, -.0001, .0001], initial.quaternion)
                    params = rm_inverse_kinematics_params_t(q_in=q + [0],
                        q_pose=np.r_[requested.position, requested.quaternion].tolist(), flag=0)
                    code, solution = algo.rm_algo_inverse_kinematics(params)
                    self.assertEqual(code, 0)
                    self.assertLess(np.max(np.abs(np.asarray(solution) - q)), 1.0)
                    result = pose_from_controller(algo.rm_algo_forward_kinematics(solution, flag=0))
                    self.assertLess(np.linalg.norm(result.position - requested.position), .00002)
                    self.assertLess(np.rad2deg(angle_between(result.quaternion, requested.quaternion)), .02)


if __name__ == "__main__":
    unittest.main()
