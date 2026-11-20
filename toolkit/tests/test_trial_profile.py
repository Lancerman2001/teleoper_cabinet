from copy import deepcopy
import unittest

import numpy as np

from teleop_toolkit.config import load_config, validate_config
from teleop_toolkit.mapping import SessionMapper
from teleop_toolkit.math3d import Pose
from teleop_toolkit.planner import ReachabilityPlanner


class TrialProfileTests(unittest.TestCase):
    def profile(self):
        config = load_config()
        config["control"].update(trial_mode=True, motion_budget_s=10, scale_factor=.1, gripper_enabled=False)
        config["safety"].update(emergency_stop_confirmed=True, axes_confirmed=False,
            max_linear_speed_m_s=.005, max_angular_speed_deg_s=2,
            max_joint_velocity_deg_s=2, max_joint_step_deg=.04,
            workspace={axis: {"min": -.05, "max": .05} for axis in "xyz"})
        return config

    def combined_profile(self):
        config = self.profile()
        config["control"].update(scale_factor=.8, motion_budget_s=60, gripper_enabled=True)
        config["safety"].update(max_linear_speed_m_s=.02, max_angular_speed_deg_s=6,
            max_joint_velocity_deg_s=8, max_joint_step_deg=.16)
        return config

    def free_workspace_profile(self):
        config = self.combined_profile()
        config["robot"]["stop_mode"] = "quick"
        config["control"].update(one_shot_free_workspace=True, scale_factor=1.0,
            verify_grip_stop=True, one_shot_restore_config=config["_config_path"])
        config["safety"].update(intent_policy="bounded", command_workspace_margin_m=0,
            workspace={axis: {"min": None, "max": None} for axis in "xyz"})
        return config

    def test_bounded_trial_is_allowed_without_claiming_verified_physical_axes(self):
        config = self.profile()
        validate_config(config, motion=True)
        self.assertFalse(config["safety"]["axes_confirmed"])

    def test_stop_confirmation_timeout_can_be_two_point_five_seconds_but_not_more(self):
        config = self.free_workspace_profile()
        config["safety"]["stop_confirmation_timeout_s"] = 2.5
        validate_config(config, motion=True)
        for invalid in (.12, 2.500001, True):
            with self.subTest(timeout=invalid):
                candidate = deepcopy(config)
                candidate["safety"]["stop_confirmation_timeout_s"] = invalid
                with self.assertRaisesRegex(ValueError, "stop_confirmation_timeout_s"):
                    validate_config(candidate, motion=True)

    def test_regular_motion_still_requires_axes_confirmation(self):
        config = self.profile()
        config["control"]["trial_mode"] = False
        with self.assertRaisesRegex(ValueError, "axes_confirmed"):
            validate_config(config, motion=True)

    def test_point_eight_gain_is_allowed_with_unverified_axes_and_bounded_trial(self):
        config = self.profile()
        config["control"]["scale_factor"] = .8
        validate_config(config, motion=True)
        self.assertFalse(config["safety"]["axes_confirmed"])

    def test_combined_trial_is_allowed_without_claiming_verified_physical_axes(self):
        config = self.combined_profile()
        validate_config(config, motion=True)
        self.assertFalse(config["safety"]["axes_confirmed"])
        self.assertTrue(config["control"]["gripper_enabled"])

    def test_combined_trial_still_rejects_exceeding_any_limit(self):
        cases = [("control", "scale_factor", .800001), ("control", "motion_budget_s", 60.001),
            ("safety", "max_linear_speed_m_s", .020001),
            ("safety", "max_angular_speed_deg_s", 6.001),
            ("safety", "max_joint_velocity_deg_s", 8.001),
            ("safety", "max_joint_step_deg", .160001)]
        for section, key, value in cases:
            with self.subTest(key=key):
                config = self.combined_profile()
                config[section][key] = value
                with self.assertRaisesRegex(ValueError, key if key != "motion_budget_s" else "运动预算"):
                    validate_config(config, motion=True)
        config = self.combined_profile()
        config["safety"]["workspace"]["x"]["max"] = .050001
        with self.assertRaisesRegex(ValueError, "workspace.x"):
            validate_config(config, motion=True)

    def test_trial_rejects_gain_above_point_eight(self):
        config = self.profile()
        config["control"]["scale_factor"] = .800001
        with self.assertRaisesRegex(ValueError, "scale_factor"):
            validate_config(config, motion=True)

    def test_trial_cannot_raise_arm_limits(self):
        for gain in (.1, .8):
            for section, key, value in [("control", "backend", "pose"),
                ("control", "scale_factor", .9), ("control", "motion_budget_s", 61),
                ("safety", "max_linear_speed_m_s", .03), ("safety", "max_angular_speed_deg_s", 12),
                ("safety", "max_joint_velocity_deg_s", 20), ("safety", "max_joint_step_deg", .4),
                ("safety", "emergency_stop_confirmed", False)]:
                with self.subTest(gain=gain, key=key):
                    config = self.profile()
                    config["control"]["scale_factor"] = gain
                    config[section][key] = value
                    with self.assertRaises(ValueError):
                        validate_config(config, motion=True)
            with self.subTest(gain=gain, key="workspace"):
                config = self.profile()
                config["control"]["scale_factor"] = gain
                config["safety"]["workspace"]["x"]["max"] = .06
                with self.assertRaises(ValueError):
                    validate_config(config, motion=True)

    def test_point_eight_gain_scales_target_without_increasing_command_speed(self):
        config = self.profile()
        config["control"]["scale_factor"] = .8
        validate_config(config, motion=True)
        measured = Pose(np.zeros(3), np.array([1., 0., 0., 0.]))
        hand = np.array([.2, .5, -.3, 0., 0., 0., 1.])
        mapper = SessionMapper(tool_axes_in_controller=np.eye(3), scale=.8)
        mapper.calibrate(hand, measured)
        mapper.update(hand, True, measured)
        moved = hand.copy()
        moved[0] += .02
        requested = mapper.update(moved, True, measured)
        self.assertAlmostEqual(requested.position[0], .016)

        def inverse(pose, seed):
            return np.r_[pose.position * 100., np.zeros(3)]

        planner = ReachabilityPlanner(inverse, [-180.] * 6, [180.] * 6,
            dict(config["safety"], control_rate_hz=config["control"]["rate_hz"]))
        planner.reset(measured, np.zeros(6))
        result = planner.plan(requested, measured, np.zeros(6), .02)
        self.assertTrue(result.accepted)
        self.assertAlmostEqual(result.pose.position[0], .0001)
        self.assertLessEqual(np.linalg.norm(result.pose.position - measured.position),
                             config["safety"]["max_linear_speed_m_s"] * .02 + 1e-12)
        self.assertLessEqual(np.max(np.abs(result.joint_deg)), .04 + 1e-12)

    def test_gripper_only_needs_no_axis_calibration_but_keeps_estop_gate(self):
        config = self.profile()
        config["control"].update(arm_enabled=False, gripper_enabled=True, trial_mode=False)
        validate_config(config, motion=True)
        config["safety"]["emergency_stop_confirmed"] = False
        with self.assertRaisesRegex(ValueError, "emergency_stop_confirmed"):
            validate_config(config, motion=True)

    def test_one_shot_gain_one_and_free_workspace_are_explicit_and_nonmutating(self):
        base = self.combined_profile()
        original = deepcopy(base)
        config = deepcopy(base)
        config["robot"]["stop_mode"] = "quick"
        config["control"].update(one_shot_free_workspace=True, scale_factor=1.0,
            verify_grip_stop=True, one_shot_restore_config=config["_config_path"])
        config["safety"].update(intent_policy="bounded", command_workspace_margin_m=0,
            workspace={axis: {"min": None, "max": None} for axis in "xyz"})
        snapshot = deepcopy(config)
        self.assertIs(validate_config(config, motion=True), config)
        self.assertEqual(config, snapshot)
        self.assertEqual(base, original)
        self.assertFalse(config["safety"]["axes_confirmed"])
        self.assertNotIn("one_shot_free_workspace", base["control"])
        self.assertEqual(base["control"]["scale_factor"], .8)
        self.assertEqual(base["safety"]["workspace"]["x"], {"min": -.05, "max": .05})

    def test_one_shot_still_requires_trial_mode_and_never_permits_gain_above_one(self):
        config = self.free_workspace_profile()
        config["control"]["scale_factor"] = 1.000001
        with self.assertRaisesRegex(ValueError, "scale_factor"):
            validate_config(config, motion=True)
        config = self.free_workspace_profile()
        config["control"]["trial_mode"] = False
        config["safety"]["axes_confirmed"] = True
        with self.assertRaisesRegex(ValueError, "one_shot_free_workspace"):
            validate_config(config, motion=True)

    def test_one_shot_workspace_must_be_all_explicit_null_not_mixed_or_missing(self):
        for axis in "xyz":
            for bounds in ({"min": -.05, "max": .05},
                           {"min": None, "max": .05},
                           {"min": -.05, "max": None},
                           {"min": None}, {"max": None}, {}):
                with self.subTest(axis=axis, bounds=bounds):
                    config = self.free_workspace_profile()
                    config["safety"]["workspace"][axis] = bounds
                    with self.assertRaisesRegex(ValueError, f"workspace.{axis}"):
                        validate_config(config, motion=True)

    def test_missing_misspelled_or_false_one_shot_flag_cannot_unlock_free_motion(self):
        for mode in ("missing", "misspelled", "false"):
            with self.subTest(mode=mode):
                config = self.free_workspace_profile()
                if mode == "false":
                    config["control"]["one_shot_free_workspace"] = False
                else:
                    config["control"].pop("one_shot_free_workspace")
                    if mode == "misspelled":
                        config["control"]["one_shot_free_workspce"] = True
                with self.assertRaisesRegex(ValueError, "workspace"):
                    validate_config(config, motion=True)

    def test_one_shot_requires_bounded_zero_margin_quick_stop_and_restore_path(self):
        for section, key, value in (("safety", "intent_policy", "hold"),
                ("safety", "command_workspace_margin_m", .002),
                ("robot", "stop_mode", "slow"),
                ("control", "verify_grip_stop", False),
                ("control", "one_shot_restore_config", "")):
            with self.subTest(key=key):
                config = self.free_workspace_profile()
                config[section][key] = value
                with self.assertRaisesRegex(ValueError, key):
                    validate_config(config, motion=True)
        config = self.free_workspace_profile()
        config["control"].pop("one_shot_restore_config")
        with self.assertRaisesRegex(ValueError, "one_shot_restore_config"):
            validate_config(config, motion=True)

    def test_one_shot_retains_rates_joint_backend_estop_and_budget_limits(self):
        for section, key, value in (("control", "backend", "pose"),
                ("control", "motion_budget_s", 60.001),
                ("safety", "max_linear_speed_m_s", .020001),
                ("safety", "max_angular_speed_deg_s", 6.001),
                ("safety", "max_joint_velocity_deg_s", 8.001),
                ("safety", "max_joint_step_deg", .160001),
                ("safety", "emergency_stop_confirmed", False)):
            with self.subTest(key=key):
                config = self.free_workspace_profile()
                config[section][key] = value
                with self.assertRaises(ValueError):
                    validate_config(config, motion=True)

    def test_stop_and_one_shot_option_types_cannot_silently_change_behavior(self):
        for section, key, bad in (("robot", "stop_mode", "fast"),
                ("robot", "stop_mode", True),
                ("control", "verify_grip_stop", 1),
                ("control", "verify_grip_stop", "false"),
                ("control", "one_shot_free_workspace", 1),
                ("control", "one_shot_free_workspace", "true"),
                ("control", "one_shot_restore_config", None),
                ("control", "one_shot_restore_config", []),
                ("control", "one_shot_restore_config", "\x00invalid")):
            with self.subTest(key=key, bad=bad):
                config = self.combined_profile()
                config[section][key] = bad
                with self.assertRaisesRegex(ValueError, key):
                    validate_config(config, motion=True)

    def test_regular_profiles_keep_their_workspace_and_gain_rules(self):
        bounded = self.combined_profile()
        bounded["control"]["scale_factor"] = 1.0
        with self.assertRaisesRegex(ValueError, "scale_factor"):
            validate_config(bounded, motion=True)
        ordinary = self.combined_profile()
        ordinary["control"]["trial_mode"] = False
        ordinary["control"]["scale_factor"] = 2
        ordinary["safety"]["axes_confirmed"] = True
        validate_config(ordinary, motion=True)
        ordinary["safety"]["workspace"] = {
            axis: {"min": None, "max": None} for axis in "xyz"}
        with self.assertRaisesRegex(ValueError, "workspace"):
            validate_config(ordinary, motion=True)


if __name__ == "__main__":
    unittest.main()
