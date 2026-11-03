from copy import deepcopy
import json
import io
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import numpy as np

from teleop_toolkit.config import load_config, validate_config
from teleop_toolkit.control import ControlEngine, Decision
from teleop_toolkit.math3d import matrix_to_quat
from teleop_toolkit.planner import ReachabilityPlanner
from teleop_toolkit.recording import SessionRecorder
from teleop_toolkit.runtime import dispatch, run_demo, run_live
from teleop_toolkit.simulation import SimulatedRobot


class ControlTests(unittest.TestCase):
    def setUp(self):
        self.config = load_config()
        self.robot = SimulatedRobot()
        self.planner = ReachabilityPlanner(self.robot.solve_ik, self.robot.lower_deg, self.robot.upper_deg,
                                           self.config["safety"])
        self.engine = ControlEngine(self.config, self.planner)
        self.index = 0
        q = matrix_to_quat(np.asarray(self.config["alignment"]["tool_axes_in_controller"]).T)
        self.pose = np.r_[[0.2, 0.5, -0.3], q[1:], q[0]]

    def step(self, grip=0, trigger=0, a=False, b=False, pose=None, stamp=None):
        self.index += 1
        now = 1_000_000_000 + self.index * 20_000_000
        frame = SimpleNamespace(timestamp_ns=self.index * 20_000_000 if stamp is None else stamp,
                                right_pose=self.pose.copy() if pose is None else pose,
                                right_grip=grip, right_trigger=trigger, right_a=a, right_b=b)
        return self.engine.tick(frame, self.robot.read(now), now)

    def align(self):
        self.step()
        self.step()
        result = self.step(trigger=1)
        self.step()
        return result

    def test_startup_and_grip_cannot_move_without_trigger_alignment(self):
        for _ in range(5):
            result = self.step(grip=1)
            self.assertIsNone(result.plan)
        self.step()
        result = self.step(grip=1)
        self.assertEqual(result.state, "WAIT_ALIGNMENT")
        self.assertFalse(self.engine.mapper.calibrated)

    def test_alignment_is_single_edge_and_has_no_arm_or_gripper_command(self):
        result = self.align()
        self.assertEqual(result.state, "READY")
        self.assertIsNone(result.plan)
        self.assertIsNone(result.gripper_position)
        generation = self.engine.mapper.generation
        self.step(trigger=1)
        generation += 1
        for _ in range(4):
            result = self.step(trigger=1)
        self.assertEqual(self.engine.mapper.generation, generation)

    def test_first_grip_is_exact_reference_then_translation_uses_scale(self):
        self.align()
        result = self.step(grip=1)
        self.assertEqual(result.status, "clutch_reference")
        self.assertIsNone(result.plan)
        moved = self.pose.copy()
        moved[0] += 0.001
        result = self.step(grip=1, pose=moved)
        self.assertTrue(result.plan.accepted)
        self.assertAlmostEqual(result.requested.position[0], 0.3505)

    def test_trigger_during_active_grip_keeps_frozen_axes(self):
        self.align()
        self.step(grip=1)
        generation, matrix = self.engine.mapper.generation, self.engine.mapper.rotation.copy()
        result = self.step(grip=1, trigger=1)
        self.assertEqual(self.engine.mapper.generation, generation)
        np.testing.assert_allclose(self.engine.mapper.rotation, matrix)
        self.assertTrue(any(e["event"] == "trigger_ignored" for e in result.events))

    def test_release_and_trigger_on_same_sample_stops_and_ends_old_segment(self):
        self.align()
        self.step(grip=1)
        result = self.step(grip=0, trigger=1)
        self.assertTrue(result.request_stop)
        self.assertTrue(any(e["event"] == "segment_end" for e in result.events))
        self.assertTrue(any(e["event"] == "alignment" for e in result.events))

    def test_no_solution_latches_until_release_and_does_not_replay_old_target(self):
        self.align()
        self.step(grip=1)
        self.robot.force_no_solution = True
        moved = self.pose.copy()
        moved[0] += 0.001
        result = self.step(grip=1, pose=moved)
        self.assertEqual(result.state, "HOLD")
        self.assertTrue(result.request_stop)
        self.robot.force_no_solution = False
        self.assertEqual(self.step(grip=1).state, "HOLD")
        self.step()
        result = self.step(grip=1)
        self.assertEqual(result.status, "clutch_reference")
        np.testing.assert_allclose(result.requested.position, self.robot.read().pose.position)

    def test_source_epoch_change_invalidates_alignment_and_requires_new_trigger(self):
        self.align()
        self.step(grip=1)
        result = self.step(grip=1, stamp=1)
        self.assertEqual(result.status, "xr_timestamp_restarted")
        self.assertTrue(result.request_stop)
        self.assertFalse(self.engine.mapper.calibrated)
        self.assertIsNone(self.step(grip=1).plan)
        self.step()
        self.assertEqual(self.step(grip=1).state, "WAIT_ALIGNMENT")

    def test_pose_jump_invalidates_even_with_increasing_timestamp(self):
        self.align()
        self.step(grip=1)
        moved = self.pose.copy()
        moved[0] += 1
        result = self.step(grip=1, pose=moved)
        self.assertEqual(result.status, "xr_pose_discontinuity")
        self.assertFalse(self.engine.mapper.calibrated)

    def test_default_like_pose_is_not_a_calibration_sample(self):
        self.step()
        self.step()
        result = self.step(trigger=1, pose=np.array([0, 0, 0, 0, 0, 0, 1]))
        self.assertEqual(result.status, "invalid_xr_input")
        self.assertFalse(self.engine.mapper.calibrated)

    def test_ab_edges_and_conflict(self):
        self.align()
        first = self.step(a=True)
        self.assertEqual(first.gripper_position, 1000)
        self.assertIsNone(self.step(a=True).gripper_position)
        for _ in range(6):
            self.step()
        self.assertEqual(self.step(b=True).gripper_position, 1)
        self.step()
        self.assertIsNone(self.step(a=True, b=True).gripper_position)

    def test_ab_works_before_trigger_alignment_without_grip(self):
        self.step()
        self.step()
        result = self.step(a=True)
        self.assertFalse(self.engine.mapper.calibrated)
        self.assertEqual(result.gripper_position, 1000)
        self.assertIsNone(result.plan)
        for _ in range(6):
            self.step()
        self.assertEqual(self.step(b=True).gripper_position, 1)

    def test_gripper_only_ignores_trigger_and_grip_and_never_makes_arm_targets(self):
        self.config["control"]["arm_enabled"] = False
        self.engine = ControlEngine(self.config, self.planner)
        self.step(grip=1, trigger=1)
        self.step(grip=1, trigger=1)
        result = self.step(grip=1, trigger=1, a=True)
        self.assertEqual(result.gripper_position, 1000)
        self.assertIsNone(result.plan)
        self.assertIsNone(result.requested)
        self.assertFalse(self.engine.mapper.calibrated)
        for _ in range(6):
            self.assertIsNone(self.step(grip=1, trigger=1).plan)
        self.assertEqual(self.step(grip=1, trigger=1, b=True).gripper_position, 1)

    def test_disabled_gripper_explains_ignored_ab(self):
        self.config["control"]["gripper_enabled"] = False
        self.step()
        self.step()
        result = self.step(a=True)
        self.assertIsNone(result.gripper_position)
        self.assertTrue(any(e.get("reason") == "disabled_for_this_profile" for e in result.events))

    def test_dispatch_gripper_only_rejects_arm_target(self):
        decision = Decision("ACTIVE", "accepted", plan=SimpleNamespace(accepted=True,
                            pose=self.robot.read().pose, joint_deg=np.zeros(6)))
        counters = {"arm_tx": 0, "gripper_tx": 0, "stop_tx": 0}
        with self.assertRaisesRegex(RuntimeError, "gripper-only"):
            dispatch(decision, self.robot, "joint", True, counters, arm_enabled=False)
        self.assertEqual(self.robot.arm_tx, 0)

    def test_dispatch_dry_run_blocks_every_actuator_including_stop(self):
        robot = SimulatedRobot(motion_enabled=False)
        decision = Decision("ACTIVE", "accepted", plan=SimpleNamespace(accepted=True,
                            pose=robot.read().pose, joint_deg=np.zeros(6)),
                            request_stop=True, gripper_position=1)
        counters = {"arm_tx": 0, "gripper_tx": 0, "stop_tx": 0}
        dispatch(decision, robot, "joint", False, counters)
        self.assertEqual(counters, {"arm_tx": 0, "gripper_tx": 0, "stop_tx": 0})
        self.assertEqual(robot.arm_tx + robot.gripper_tx + robot.stop_count, 0)

    def test_stop_discards_same_decision_arm_plan_even_without_monitor(self):
        decision = Decision('ACTIVE', 'grip_released', request_stop=True,
            plan=SimpleNamespace(accepted=True, pose=self.robot.read().pose, joint_deg=np.zeros(6)),
            gripper_position=1000)
        counters = dict(arm_tx=0, gripper_tx=0, stop_tx=0)
        dispatch(decision, self.robot, 'joint', True, counters)
        self.assertEqual(self.robot.stop_count, 1)
        self.assertEqual(counters['arm_tx'], 0)
        # A/B remains independent; a stop decision never resurrects an arm plan.
        self.assertEqual(counters['gripper_tx'], 1)

    def test_slow_arm_dispatch_does_not_send_gripper_with_expired_input(self):
        decision = Decision("ACTIVE", "accepted", plan=SimpleNamespace(accepted=True,
                            pose=self.robot.read().pose, joint_deg=np.zeros(6)), gripper_position=1)
        counters = {"arm_tx": 0, "gripper_tx": 0, "stop_tx": 0}
        checks = iter([True, False])
        with self.assertRaises(TimeoutError):
            dispatch(decision, self.robot, "joint", True, counters, fresh_check=lambda: next(checks))
        self.assertEqual(counters["arm_tx"], 1)
        self.assertEqual(counters["gripper_tx"], 0)


class LiveLoopMockTests(unittest.TestCase):
    def make_devices(self, config, motion):
        robot = SimulatedRobot(motion_enabled=motion)
        q = matrix_to_quat(np.asarray(config["alignment"]["tool_axes_in_controller"]).T)

        class Source:
            def __init__(self):
                self.i = 0
                self.closed = False

            def connect(self):
                pass

            def close(self):
                self.closed = True

            def read(self):
                self.i += 1
                position = np.array([0.2 + (0.001 if self.i >= 6 else 0), 0.5, -0.3])
                return SimpleNamespace(timestamp_ns=self.i * 20_000_000,
                                       right_pose=np.r_[position, q[1:], q[0]],
                                       right_grip=1.0 if self.i >= 5 else 0.0,
                                       right_trigger=1.0 if self.i == 3 else 0.0, right_a=False, right_b=False)

        source = Source()
        module = SimpleNamespace(InputUnavailable=ValueError,
                                 RealManBackend=lambda robot_config, motion_enabled, **kwargs: robot,
                                 XrSource=lambda: source)
        return robot, source, module

    def test_live_dry_run_cleanup_has_zero_actuator_calls(self):
        config = load_config()
        with tempfile.TemporaryDirectory() as root:
            config["recording"]["root"] = root
            robot, source, module = self.make_devices(config, False)
            with patch.dict("sys.modules", {"teleop_toolkit.hardware": module}), patch("sys.stdout", new_callable=io.StringIO):
                result = run_live(config, enable_motion=False, seconds=0.14)
            self.assertEqual(result["arm_tx"] + result["gripper_tx"] + result["stop_tx"], 0)
            self.assertTrue(robot.closed and source.closed)
            self.assertEqual(robot.stop_count, 0)

    def test_first_transmission_error_still_attempts_stop_and_closes_devices(self):
        config = load_config()
        # This case exercises the arm failure path; no peripheral worker or
        # physical endpoint belongs in this synthetic test.
        config["control"]["gripper_enabled"] = False
        config["safety"]["axes_confirmed"] = config["safety"]["emergency_stop_confirmed"] = True
        config["safety"]["workspace"] = {axis: {"min": -1, "max": 1} for axis in "xyz"}
        with tempfile.TemporaryDirectory() as root:
            config["recording"]["root"] = root
            robot, source, module = self.make_devices(config, True)

            def failed_send(joints):
                raise RuntimeError("simulated first send failure")

            robot.send_joint = failed_send
            with patch.dict("sys.modules", {"teleop_toolkit.hardware": module}), patch("builtins.input", return_value="OK"), patch("sys.stdout", new_callable=io.StringIO):
                with self.assertRaisesRegex(RuntimeError, "first send failure"):
                    run_live(config, enable_motion=True, seconds=0.4)
            self.assertEqual(robot.stop_count, 1)
            self.assertTrue(robot.closed and source.closed)
            metadata = json.loads(next(Path(root).glob("*/session.json")).read_text())
            self.assertEqual(metadata["arm_attempts"], 1)
            self.assertEqual(metadata["arm_tx"], 0)
            self.assertEqual(metadata["stop_tx"], 1)
            self.assertEqual(metadata["result"], "fault")


class EndToEndTests(unittest.TestCase):
    def test_demo_records_images_states_recalibration_hold_and_gripper(self):
        config = load_config()
        with tempfile.TemporaryDirectory() as root:
            # A simulated run must not even import/construct a hardware adapter.
            with patch.dict("sys.modules", {"teleop_toolkit.hardware": None}):
                result = run_demo(config, root)
            self.assertGreater(result["arm_tx"], 0)
            self.assertEqual(result["gripper_tx"], 2)
            self.assertIn("HOLD", result["states_observed"])
            path = Path(result["session"])
            meta = json.loads((path / "session.json").read_text())
            self.assertTrue(meta["simulation"])
            self.assertEqual(meta["rows"], 240)
            rows = [json.loads(line) for line in (path / "states.jsonl").read_text().splitlines()]
            self.assertTrue(all(not row["demonstration_valid"] for row in rows))
            self.assertTrue(all(len(row["joint_deg"]) == 6 for row in rows))
            images = [json.loads(line) for line in (path / "frames/index.jsonl").read_text().splitlines()]
            self.assertTrue(all((path / row["file"]).is_file() and row["synthetic"] for row in images))
            events = [json.loads(line) for line in (path / "events.jsonl").read_text().splitlines()]
            self.assertEqual(sum(e["event"] == "alignment" for e in events), 3)
            self.assertTrue(any(e["event"] == "tracking_invalidated" for e in events))

    def test_complete_dry_run_demo_makes_zero_actuator_calls(self):
        with tempfile.TemporaryDirectory() as root:
            result = run_demo(load_config(), root, dry_run=True)
            self.assertEqual(result["arm_tx"] + result["gripper_tx"] + result["stop_tx"], 0)

    def test_recording_never_pairs_future_image_and_marks_time_source(self):
        with tempfile.TemporaryDirectory() as root:
            recorder = SessionRecorder(root, {"simulation": True})
            recorder.synthetic_frame(0, 200)
            recorder.state({"pc_monotonic_ns": 100})
            recorder.state({"pc_monotonic_ns": 210})
            recorder.close(result="completed")
            rows = [json.loads(line) for line in (recorder.path / "states.jsonl").read_text().splitlines()]
            self.assertIsNone(rows[0]["camera_frame"])
            self.assertEqual(rows[1]["camera_frame"]["timestamp_ns"], 200)
            self.assertGreaterEqual(rows[1]["camera_age_ms"], 0)

    def test_motion_configuration_cannot_silently_use_unset_workspace(self):
        config = load_config()
        with self.assertRaises(ValueError):
            validate_config(config, motion=True)
        preview = deepcopy(config)
        self.assertIs(validate_config(preview), preview)

    def test_bad_axis_matrix_is_rejected(self):
        config = load_config()
        config["alignment"]["xr_axis_convention"] = np.ones((3, 3)).tolist()
        with self.assertRaises(ValueError):
            validate_config(config)


if __name__ == "__main__":
    unittest.main()
