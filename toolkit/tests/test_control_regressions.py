"""Regression cases found by independent control/data review."""

from copy import deepcopy
import json
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import Mock

import numpy as np

from teleop_toolkit.config import load_config, validate_config
from teleop_toolkit.control import ControlEngine, Decision
from teleop_toolkit.math3d import Pose, matrix_to_quat
from teleop_toolkit.planner import ReachabilityPlanner
from teleop_toolkit.recording import SessionRecorder
from teleop_toolkit.runtime import dispatch, record_tick
from teleop_toolkit.simulation import SimulatedRobot


class ConfigurationTypeRegressionTests(unittest.TestCase):
    def test_quoted_numeric_settings_fail_validation_before_hardware_setup(self):
        # A quoted YAML number must not validate and then fail arithmetic after
        # the SDK has been connected. Reject it at the configuration boundary.
        for section, key, value in (("control", "rate_hz", "50"),
                                    ("alignment", "trigger_on", "0.8"),
                                    ("safety", "xr_timeout_ms", "200"),
                                    ("robot", "port", "8080")):
            with self.subTest(section=section, key=key):
                config = deepcopy(load_config())
                config[section][key] = value
                with self.assertRaises(ValueError):
                    validate_config(config)


class AlignmentGripperRegressionTests(unittest.TestCase):
    def make_engine(self):
        self.config = load_config()
        self.robot = SimulatedRobot()
        planner = ReachabilityPlanner(self.robot.solve_ik, self.robot.lower_deg,
                                      self.robot.upper_deg, self.config["safety"])
        self.engine = ControlEngine(self.config, planner)
        self.index = 0
        q = matrix_to_quat(np.asarray(self.config["alignment"]["tool_axes_in_controller"]).T)
        self.pose = np.r_[[.2, .5, -.3], q[1:], q[0]]
        self.step()
        self.step()

    def step(self, *, trigger=0, grip=0, a=False, b=False, move=0):
        self.index += 1
        self.now_ns = 1_000_000_000 + self.index * 20_000_000
        pose = self.pose.copy()
        pose[0] += move
        frame = SimpleNamespace(timestamp_ns=self.index * 20_000_000, right_pose=pose,
            right_trigger=trigger, right_grip=grip, right_a=a, right_b=b)
        return self.engine.tick(frame, self.robot.read(self.now_ns), self.now_ns)

    def test_trigger_alignment_preserves_independent_a_and_b_edges(self):
        for button, position in (("a", 1000), ("b", 1)):
            with self.subTest(button=button):
                self.make_engine()
                decision = self.step(trigger=1, **{button: True})
                self.assertEqual(decision.status, "aligned_release_trigger_then_grip")
                self.assertEqual(decision.gripper_position, position)
                self.assertIsNone(decision.plan)
                self.assertIsNone(decision.requested)
                self.assertEqual([e["event"] for e in decision.events], ["alignment", "gripper_request"])
                self.assertIsNone(self.step(**{button: True}).gripper_position)

    def test_alignment_still_ignores_conflicting_a_and_b(self):
        self.make_engine()
        decision = self.step(trigger=1, a=True, b=True)
        self.assertEqual(decision.state, "READY")
        self.assertIsNone(decision.gripper_position)
        self.assertTrue(any(e["event"] == "alignment" for e in decision.events))
        self.assertTrue(any(e["event"] == "gripper_conflict_ignored" for e in decision.events))
        self.assertIsNone(self.engine.last_gripper_ns)

    def test_alignment_respects_disabled_gripper_profile(self):
        self.make_engine()
        self.config["control"]["gripper_enabled"] = False
        decision = self.step(trigger=1, a=True)
        self.assertTrue(self.engine.mapper.calibrated)
        self.assertIsNone(decision.gripper_position)
        self.assertTrue(any(e["event"] == "gripper_request_ignored" and
                            e.get("reason") == "disabled_for_this_profile" for e in decision.events))

    def test_alignment_does_not_reset_gripper_rate_limit(self):
        self.make_engine()
        self.assertEqual(self.step(a=True).gripper_position, 1000)
        sent_at = self.engine.last_gripper_ns
        self.step()
        decision = self.step(trigger=1, b=True)
        self.assertEqual(decision.state, "READY")
        self.assertIsNone(decision.gripper_position)
        self.assertEqual(self.engine.last_gripper_ns, sent_at)
        self.assertTrue(any(e["event"] == "gripper_rate_limited" for e in decision.events))

    def test_realignment_can_stop_arm_and_queue_ab_from_the_same_sample(self):
        for button, position in (("a", 1000), ("b", 1)):
            with self.subTest(button=button):
                self.make_engine()
                self.step(trigger=1)
                self.step()
                self.assertEqual(self.step(grip=1).state, "ACTIVE")
                decision = self.step(trigger=1, **{button: True})
                self.assertTrue(decision.request_stop)
                self.assertEqual(decision.gripper_position, position)
                self.assertIsNone(decision.plan)
                self.assertFalse(self.engine.mapper.active)
                self.assertTrue(any(e["event"] == "segment_end" for e in decision.events))
                worker = SimpleNamespace(submit=Mock(return_value=1))
                counters = {"arm_tx": 0, "gripper_tx": 0, "stop_tx": 0}
                deadline = self.now_ns + 200_000_000
                dispatch(decision, self.robot, "joint", True, counters,
                         gripper_worker=worker, gripper_deadline_ns=deadline)
                self.assertEqual(self.robot.stop_count, 1)
                self.assertEqual(counters["arm_tx"], 0)
                self.assertEqual(counters["gripper_tx"], 0)
                worker.submit.assert_called_once_with(position, deadline_ns=deadline)

    def test_hold_latch_still_blocks_ab_on_the_recovery_sample(self):
        for trigger in (0, 1):
            with self.subTest(trigger=trigger):
                self.make_engine()
                self.step(trigger=1)
                self.step()
                self.step(grip=1)
                self.robot.force_no_solution = True
                self.assertEqual(self.step(grip=1, move=.001).state, "HOLD")
                self.assertTrue(self.engine.hold_latched)
                recovery = self.step(trigger=trigger, a=True)
                self.assertEqual(recovery.state, "READY")
                self.assertFalse(self.engine.hold_latched)
                self.assertIsNone(recovery.gripper_position)
                self.assertIsNone(self.engine.last_gripper_ns)


class SampleTimePairingRegressionTests(unittest.TestCase):
    def record_one_state(self, recorder):
        measured = Pose(np.array([.35, 0, .35]), np.array([1., 0, 0, 0]))
        snapshot = SimpleNamespace(joint_deg=np.zeros(6), pose=measured, gripper={},
                                   read_started_ns=100, read_finished_ns=120)
        plan = SimpleNamespace(accepted=True, pose=measured, joint_deg=np.zeros(6),
                               attempts=1, scale=1.0)
        decision = Decision("ACTIVE", "accepted", requested=measured, plan=plan)
        engine = SimpleNamespace(mapper=SimpleNamespace(generation=1))
        record_tick(recorder, decision, snapshot, None, engine,
                    {"arm_tx": 1, "gripper_tx": 0, "stop_tx": 0},
                    now_ns=200, mode="motion")

    def test_image_after_robot_sample_is_not_paired_even_if_before_log_write(self):
        with tempfile.TemporaryDirectory() as directory:
            recorder = SessionRecorder(directory, {"simulation": True})
            recorder.synthetic_frame(0, 130)
            self.record_one_state(recorder)
            recorder.close(result="completed")
            row = json.loads((recorder.path / "states.jsonl").read_text().strip())
            self.assertIsNone(row["camera_frame"])
            self.assertEqual(row["state_timestamp_ns"], 110)
            self.assertEqual(row["pc_monotonic_ns"], 200)

    def test_prior_image_is_selected_by_state_sample_time_not_latest_log_time(self):
        with tempfile.TemporaryDirectory() as directory:
            recorder = SessionRecorder(directory, {"simulation": True})
            recorder.synthetic_frame(0, 90)
            recorder.synthetic_frame(1, 130)
            self.record_one_state(recorder)
            recorder.close(result="completed")
            row = json.loads((recorder.path / "states.jsonl").read_text().strip())
            self.assertEqual(row["camera_frame"]["timestamp_ns"], 90)
            self.assertAlmostEqual(row["camera_age_ms"], (110 - 90) / 1e6)


if __name__ == "__main__":
    unittest.main()
