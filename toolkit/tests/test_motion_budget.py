"""Live-budget integration tests with synthetic endpoints and a virtual clock."""
from copy import deepcopy
import io
import json
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import MagicMock, patch

import numpy as np

from teleop_toolkit.config import load_config
from teleop_toolkit.math3d import Pose, euler_to_quat, matrix_to_quat
from teleop_toolkit.runtime import MotionBudget, read_control_snapshot, run_live
from teleop_toolkit.simulation import SimulatedRobot


class Clock:
    def __init__(self):
        self.now = 100.0

    def monotonic(self):
        return self.now

    def monotonic_ns(self):
        return round(self.now * 1e9)

    def sleep(self, seconds):
        self.now += max(0, seconds)


class BudgetRobot(SimulatedRobot):
    def __init__(self, clock, *, motion=True, delay_phase=None, delay_seconds=.06):
        super().__init__(motion_enabled=motion)
        self.clock = clock
        self.delay_phase = delay_phase
        self.delay_seconds = delay_seconds
        self.source = None
        self.delayed = False
        self.sent_times = []
        self.stop_all_count = 0

    def delay_once(self, phase):
        if not self.delayed and self.delay_phase == phase and self.source.i >= self.source.first_grip + 1:
            self.clock.now += self.delay_seconds
            self.delayed = True

    def read(self, now_ns=None):
        self.delay_once("read")
        return super().read(self.clock.monotonic_ns())

    def solve_ik(self, pose, seed_deg):
        self.delay_once("ik")
        return super().solve_ik(pose, seed_deg)

    def send_joint(self, joint_deg):
        self.sent_times.append(self.clock.monotonic_ns())
        super().send_joint(joint_deg)
        self.delay_once("send")

    def stop_all(self):
        self.stop_all_count += 1
        self.stop()


class Source:
    def __init__(self, config, *, first_grip=5, gripper_at_first_send=False):
        self.i = 0
        self.first_grip = first_grip
        self.closed = False
        self.gripper_at_first_send = gripper_at_first_send
        self.q = matrix_to_quat(np.asarray(config["alignment"]["tool_axes_in_controller"]).T)

    def connect(self):
        pass

    def close(self):
        self.closed = True

    def read(self):
        self.i += 1
        # Deliberate release/recalibrate/reengage attempts long after a short
        # budget expires. They must remain visible in raw input but cannot act.
        gap = self.first_grip + 20
        grip = self.i >= self.first_grip and self.i not in (gap, gap + 1, gap + 2)
        trigger = self.i == self.first_grip - 2 or self.i == gap + 1
        position = np.array([.2 + (.001 if self.i > self.first_grip else 0), .5, -.3])
        return SimpleNamespace(timestamp_ns=self.i * 20_000_000,
            right_pose=np.r_[position, self.q[1:], self.q[0]], right_grip=float(grip),
            right_trigger=float(trigger),
            right_a=(self.gripper_at_first_send and self.i == self.first_grip + 1) or self.i == gap + 5,
            right_b=self.i == gap + 7)


class MotionBudgetTests(unittest.TestCase):
    def test_unlimited_budget_is_disabled_and_cannot_be_enabled_without_a_deadline(self):
        budget = MotionBudget(None, enabled=False)
        self.assertIsNone(budget.seconds)
        self.assertFalse(budget.expired(10**18))
        with self.assertRaisesRegex(ValueError, "requires a finite positive duration"):
            MotionBudget(None, enabled=True)

    def exercise(self, *, motion=True, budget=.1, first_grip=5, duration=1.0,
                 delay_phase=None, gripper_at_first_send=False):
        config = deepcopy(load_config())
        config["control"]["motion_budget_s"] = budget
        config["safety"]["axes_confirmed"] = config["safety"]["emergency_stop_confirmed"] = True
        config["safety"]["workspace"] = {axis: {"min": -1, "max": 1} for axis in "xyz"}
        clock = Clock()
        source = Source(config, first_grip=first_grip, gripper_at_first_send=gripper_at_first_send)
        robot = BudgetRobot(clock, motion=motion, delay_phase=delay_phase)
        robot.source = source
        fake_hardware = SimpleNamespace(InputUnavailable=ValueError,
            RealManBackend=lambda robot_config, motion_enabled, **kwargs: robot, XrSource=lambda: source)
        # A live-config test must never spawn a real SDK connection. These
        # cases expire before any permitted gripper dispatch; the async worker
        # therefore stays idle while still exercising its runtime wiring.
        worker = MagicMock()
        worker.start.return_value = {"simulation": True}
        worker.poll.return_value = []
        worker.close.return_value = []
        with tempfile.TemporaryDirectory() as directory:
            config["recording"]["root"] = directory
            with patch.dict("sys.modules", {"teleop_toolkit.hardware": fake_hardware}), \
                 patch("teleop_toolkit.runtime.GripperWorker", return_value=worker, create=True) as worker_type, \
                 patch("builtins.input", return_value="OK"), \
                 patch("sys.stdout", new_callable=io.StringIO), \
                 patch("teleop_toolkit.runtime.time.monotonic", side_effect=clock.monotonic), \
                 patch("teleop_toolkit.runtime.time.monotonic_ns", side_effect=clock.monotonic_ns), \
                 patch("teleop_toolkit.runtime.time.sleep", side_effect=clock.sleep):
                result = run_live(config, enable_motion=motion, seconds=duration)
            if not motion:
                worker_type.assert_not_called()
            worker.submit.assert_not_called()
            path = next(Path(directory).glob("session-*"))
            metadata = json.loads((path / "session.json").read_text())
            rows = [json.loads(line) for line in (path / "states.jsonl").read_text().splitlines()]
            events = [json.loads(line) for line in (path / "events.jsonl").read_text().splitlines()]
        return SimpleNamespace(result=result, metadata=metadata, rows=rows, events=events,
                               robot=robot, source=source, worker=worker)

    def test_budget_starts_at_first_grip_then_holds_and_keeps_recording(self):
        trial = self.exercise(first_grip=82, duration=3.4)
        starts = [event for event in trial.events if event["event"] == "motion_budget_started"]
        self.assertEqual(len(starts), 1)
        self.assertGreater(starts[0]["pc_monotonic_ns"], 101_500_000_000)
        self.assertGreater(trial.result["arm_tx"], 0)
        holds = [row for row in trial.rows if row["status"] == "motion_budget_exhausted"]
        self.assertGreater(len(holds), 50)
        self.assertGreater(trial.rows[-1]["pc_monotonic_ns"] - holds[0]["pc_monotonic_ns"], 1_000_000_000)
        self.assertEqual(holds[0]["arm_tx"], trial.rows[-1]["arm_tx"])
        self.assertEqual(trial.result["result"], "duration_limit")
        self.assertEqual(trial.robot.stop_count, 1)
        self.assertEqual(trial.robot.stop_all_count, 0)
        trial.worker.cancel_pending.assert_any_call(hold=True)
        self.assertEqual(trial.result["stop_tx"], 1)
        self.assertEqual(sum(e["event"] == "alignment" for e in trial.events), 1)
        self.assertEqual(sum(e["event"] == "segment_start" for e in trial.events), 1)
        self.assertEqual(trial.result["gripper_tx"], 0)
        self.assertTrue(trial.robot.closed and trial.source.closed)

    def test_read_and_ik_crossing_deadline_cannot_send_a_late_target(self):
        for phase in ("read", "ik"):
            with self.subTest(phase=phase):
                trial = self.exercise(budget=.05, delay_phase=phase)
                self.assertTrue(trial.robot.delayed)
                self.assertEqual(trial.result["arm_tx"], 0)
                self.assertEqual(trial.result["result"], "duration_limit")
                self.assertTrue(any(row["status"] == "motion_budget_exhausted" for row in trial.rows))
                self.assertEqual(trial.robot.stop_count, 1)
                self.assertEqual(trial.robot.stop_all_count, 0)

    def test_send_crossing_deadline_becomes_hold_and_blocks_same_frame_gripper(self):
        trial = self.exercise(budget=.05, delay_phase="send", gripper_at_first_send=True)
        self.assertEqual(trial.result["arm_tx"], 1)
        self.assertEqual(trial.result["gripper_tx"], 0)
        self.assertEqual(trial.result["result"], "duration_limit")
        self.assertIsNone(trial.metadata["error"])
        self.assertEqual(trial.robot.stop_count, 1)
        self.assertEqual(trial.robot.stop_all_count, 0)
        self.assertGreater(len([row for row in trial.rows if row["status"] == "motion_budget_exhausted"]), 10)

    def test_dry_run_is_not_subject_to_live_budget_and_has_zero_actuators(self):
        trial = self.exercise(motion=False, budget=.001)
        self.assertEqual(trial.result["arm_tx"] + trial.result["gripper_tx"] + trial.result["stop_tx"], 0)
        self.assertFalse(any(row["status"] == "motion_budget_exhausted" for row in trial.rows))
        self.assertFalse(any(event["event"].startswith("motion_budget_") for event in trial.events))

    def test_live_fk_control_does_not_replace_recorded_controller_feedback(self):
        measured = Pose(np.array([.35, 0, .35]), euler_to_quat([.001, 0, 0]))
        continuous = Pose(np.array([.35001, 0, .35]), euler_to_quat([0, 0, 0]))
        robot = SimpleNamespace(read=lambda: SimpleNamespace(pose=measured, joint_deg=np.zeros(6)),
                                fk=lambda joint: continuous)
        snapshot = read_control_snapshot(robot, use_fk=True)
        np.testing.assert_allclose(snapshot.controller_pose.quaternion, measured.quaternion)
        np.testing.assert_allclose(snapshot.pose.quaternion, continuous.quaternion)
        np.testing.assert_allclose(snapshot.pose.position, continuous.position)


if __name__ == "__main__":
    unittest.main()
