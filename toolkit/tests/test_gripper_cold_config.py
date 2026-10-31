"""Configuration and CLI checks only: no hardware or SDK is initialized."""

import contextlib
from copy import deepcopy
import io
import os
from pathlib import Path
import subprocess
import sys
import types
import unittest
from unittest.mock import Mock, patch

from teleop_toolkit import cli
from teleop_toolkit.config import load_config, validate_config


class GripperColdConfigTests(unittest.TestCase):
    def profile(self):
        config = load_config()
        config["robot"].update(gripper_cold_start=True, stop_mode="slow",
                               stop_hold_current_joint=False)
        config["control"].update(gripper_cold_start_test=True, arm_enabled=False,
                                 gripper_enabled=True, trial_mode=False,
                                 one_shot_free_workspace=False, one_shot_speedup_trial=False,
                                 verify_grip_stop=False, verify_stop_before_speedup=False)
        config["safety"].update(axes_confirmed=False, emergency_stop_confirmed=True,
                                workspace={axis: {"min": None, "max": None} for axis in "xyz"})
        config["recording"]["camera"]["enabled"] = False
        return config

    def mock_runner(self):
        module = types.ModuleType("teleop_toolkit.gripper_startup")
        module.run_gripper_startup = Mock(name="run_gripper_startup")
        return module

    def test_cold_ab_only_motion_needs_no_arm_workspace_or_axis_confirmation(self):
        config = self.profile()
        before = deepcopy(config)
        self.assertIs(validate_config(config, motion=True), config)
        self.assertEqual(config, before)
        self.assertEqual(config["robot"]["stop_mode"], "slow")

    def test_both_cold_flags_are_explicit_strict_booleans_and_must_agree(self):
        for section, key in (("control", "gripper_cold_start_test"),
                             ("robot", "gripper_cold_start")):
            for invalid in (False, None, 1, 0, "true"):
                with self.subTest(section=section, invalid=invalid):
                    config = self.profile()
                    config[section][key] = invalid
                    with self.assertRaisesRegex(ValueError, "gripper_cold_start"):
                        validate_config(config)
            config = self.profile()
            config[section].pop(key)
            with self.assertRaisesRegex(ValueError, "gripper_cold_start"):
                validate_config(config)

    def test_cold_profile_cannot_enable_arm_disable_gripper_or_enable_camera(self):
        for section, key, value in (("control", "arm_enabled", True),
                                     ("control", "gripper_enabled", False)):
            with self.subTest(key=key):
                config = self.profile()
                config[section][key] = value
                with self.assertRaisesRegex(ValueError, key):
                    validate_config(config)
        config = self.profile()
        config["recording"]["camera"]["enabled"] = True
        with self.assertRaisesRegex(ValueError, "camera.enabled"):
            validate_config(config)

    def test_cold_profile_rejects_arm_trial_and_stop_hold_features(self):
        for section, key in (("control", "one_shot_free_workspace"),
                             ("control", "one_shot_speedup_trial"),
                             ("control", "verify_grip_stop"),
                             ("control", "verify_stop_before_speedup"),
                             ("robot", "stop_hold_current_joint")):
            with self.subTest(key=key):
                config = self.profile()
                config[section][key] = True
                with self.assertRaisesRegex(ValueError, key):
                    validate_config(config)

    def test_cold_motion_keeps_estop_confirmation_gate(self):
        config = self.profile()
        config["safety"]["emergency_stop_confirmed"] = False
        validate_config(config, motion=False)
        with self.assertRaisesRegex(ValueError, "emergency_stop_confirmed"):
            validate_config(config, motion=True)

    def test_nullable_workspace_is_not_relaxed_for_normal_arm_or_ab_runtime(self):
        for arm_enabled in (False, True):
            with self.subTest(arm_enabled=arm_enabled):
                config = self.profile()
                config["control"].update(gripper_cold_start_test=False, arm_enabled=arm_enabled)
                config["robot"]["gripper_cold_start"] = False
                config["safety"]["axes_confirmed"] = True
                with self.assertRaisesRegex(ValueError, "workspace.x"):
                    validate_config(config, motion=True)

    def test_cold_mode_still_rejects_half_missing_bounds_and_bad_controller_parameters(self):
        config = self.profile()
        config["safety"]["workspace"]["x"] = {"min": None, "max": .1}
        with self.assertRaisesRegex(ValueError, "workspace.x"):
            validate_config(config, motion=True)
        for key, invalid in (("ip", ""), ("model", "other-arm"),
                             ("port", 65536), ("port", True), ("stop_mode", "unknown")):
            with self.subTest(key=key, invalid=invalid):
                config = self.profile()
                config["robot"][key] = invalid
                with self.assertRaisesRegex(ValueError, "robot." + key):
                    validate_config(config)

    def test_normal_defaults_are_unchanged_and_need_no_cold_flags(self):
        config = load_config()
        before = deepcopy(config)
        self.assertNotIn("gripper_cold_start", config["robot"])
        self.assertNotIn("gripper_cold_start_test", config["control"])
        validate_config(config)
        self.assertEqual(config, before)

    def test_cli_dispatches_only_to_specialized_runner_with_explicit_options(self):
        config = self.profile()
        module = self.mock_runner()
        with patch.object(cli, "load_config", return_value=config) as loader, \
                patch.dict(sys.modules, {module.__name__: module}):
            cli.main(["gripper-startup-test", "--config", "cold.yaml", "--enable-motion", "--seconds", "8.5"])
        loader.assert_called_once_with("cold.yaml")
        module.run_gripper_startup.assert_called_once_with(config, enable_motion=True, seconds=8.5)

    def test_cli_without_motion_permission_passes_false_to_runner(self):
        config = self.profile()
        config["safety"]["emergency_stop_confirmed"] = False
        module = self.mock_runner()
        with patch.object(cli, "load_config", return_value=config), \
                patch.dict(sys.modules, {module.__name__: module}):
            cli.main(["--config", "cold.yaml", "gripper-startup-test"])
        module.run_gripper_startup.assert_called_once_with(config, enable_motion=False, seconds=None)

    def test_cli_rejects_cold_run_and_dry_run_before_importing_runtime(self):
        real_import = __import__

        def guarded_import(name, *args, **kwargs):
            if name in ("runtime", "teleop_toolkit.runtime"):
                self.fail("cold profile imported the arm runtime")
            return real_import(name, *args, **kwargs)

        for command in ("run", "dry-run"):
            with self.subTest(command=command), patch.object(cli, "load_config", return_value=self.profile()), \
                    patch("builtins.__import__", side_effect=guarded_import), contextlib.redirect_stderr(io.StringIO()) as stderr:
                with self.assertRaises(SystemExit) as exited:
                    cli.main([command])
                self.assertEqual(exited.exception.code, 1)
                self.assertIn("gripper-startup-test", stderr.getvalue())

    def test_specialized_command_requires_cold_profile_and_estop_when_enabled(self):
        module = self.mock_runner()
        normal = load_config()
        not_confirmed = self.profile()
        not_confirmed["safety"]["emergency_stop_confirmed"] = False
        for config, expected in ((normal, "gripper_cold_start"),
                                  (not_confirmed, "emergency_stop_confirmed")):
            with self.subTest(expected=expected), patch.object(cli, "load_config", return_value=config), \
                    patch.dict(sys.modules, {module.__name__: module}), contextlib.redirect_stderr(io.StringIO()) as stderr:
                with self.assertRaises(SystemExit) as exited:
                    cli.main(["gripper-startup-test", "--enable-motion"])
                self.assertEqual(exited.exception.code, 1)
                self.assertIn(expected, stderr.getvalue())
        module.run_gripper_startup.assert_not_called()

    def test_seconds_must_be_finite_and_positive_before_runner_is_imported(self):
        module = self.mock_runner()
        for value in ("0", "-1", "nan", "inf"):
            with self.subTest(value=value), patch.object(cli, "load_config", return_value=self.profile()), \
                    patch.dict(sys.modules, {module.__name__: module}), contextlib.redirect_stderr(io.StringIO()):
                with self.assertRaises(SystemExit) as exited:
                    cli.main(["gripper-startup-test", "--seconds", value])
                self.assertEqual(exited.exception.code, 1)
        module.run_gripper_startup.assert_not_called()

    def test_verify_accepts_cold_profile_without_dispatching_runner(self):
        config = self.profile()
        with patch.object(cli, "load_config", return_value=config), \
                patch.object(cli, "verify", return_value=0) as verify:
            with self.assertRaises(SystemExit) as exited:
                cli.main(["verify", "--report", "offline.json"])
        self.assertEqual(exited.exception.code, 0)
        verify.assert_called_once_with(config, "offline.json")

    def test_help_is_explicit_and_imports_no_device_or_runtime_module(self):
        root = str(Path(cli.__file__).resolve().parents[1])
        script = """
import builtins, sys
real_import = builtins.__import__
def guarded(name, *args, **kwargs):
    blocked = ('Robotic_Arm', 'xrobotoolkit_sdk', 'hardware', 'runtime', 'gripper_startup')
    if any(part in blocked for part in name.split('.')):
        raise AssertionError('unexpected device import: ' + name)
    return real_import(name, *args, **kwargs)
builtins.__import__ = guarded
from teleop_toolkit.cli import main
main(['gripper-startup-test', '--help'])
"""
        result = subprocess.run([sys.executable, "-c", script], capture_output=True,
                                text=True, env=dict(os.environ, PYTHONPATH=root,
                                                    PYTHONDONTWRITEBYTECODE="1"), timeout=10)
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertIn("A/B", result.stdout)
        self.assertIn("机械臂不运动", result.stdout)
        self.assertIn("--enable-motion", result.stdout)
        self.assertIn("--seconds", result.stdout)


if __name__ == "__main__":
    unittest.main()
