"""Synthetic live-loop regressions for slow peripheral commands; no devices."""
from copy import deepcopy
import io
import json
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import numpy as np

from teleop_toolkit.config import load_config
from teleop_toolkit.control import Decision
from teleop_toolkit.math3d import matrix_to_quat
from teleop_toolkit.runtime import collect_gripper_events, dispatch, run_live
from teleop_toolkit.simulation import SimulatedRobot


class VirtualClock:
    def __init__(self):
        self.now = 100.0

    def monotonic(self):
        return self.now

    def monotonic_ns(self):
        return round(self.now * 1e9)

    def sleep(self, seconds):
        self.now += max(0, seconds)


class SlowWorker:
    """Model a one-second in-flight SDK call without blocking the caller.

    Worker protocol tests exercise actual processes elsewhere. This endpoint
    lets these tests measure runtime input/arm continuity with a virtual clock.
    """

    def __init__(self, clock, trace, *, fault_at=None, close_error=False):
        self.clock, self.trace = clock, trace
        self.command_timeout_s = 3.0
        self.fault_at, self.close_error = fault_at, close_error
        self.source = None
        self.events, self.pending = [], []
        self.active = None
        self.requests, self.started, self.cancel_calls = [], [], []
        self.ever_started = self.fault_sent = False
        self.closed = False

    def event(self, name, request, **extra):
        return {"event": name, "kind": request["kind"],
                "request_id": request["request_id"],
                "pc_monotonic_ns": self.clock.monotonic_ns(), **extra}

    def start(self):
        self.trace.append("worker_start")
        return {"simulation": True}

    def submit(self, position, *, deadline_ns, request_id=None):
        request = {"kind": "move", "request_id": request_id or len(self.requests) + 1,
                   "position": position, "deadline_ns": deadline_ns}
        self.requests.append(request)
        self.pending.append(request)
        self.events.append(self.event("gripper_queued", request))
        return request["request_id"]

    def poll(self):
        if self.fault_at is not None and not self.fault_sent and self.source.i >= self.fault_at:
            self.fault_sent = True
            request = self.active or {"kind": "move", "request_id": "failed"}
            self.events.append(self.event("gripper_fault", request, error="synthetic SDK failure"))
            self.active = None
        if self.active is not None and self.clock.monotonic_ns() >= self.active["done_ns"]:
            self.events.append(self.event("gripper_completed", self.active))
            self.active = None
        if self.active is None and self.pending and not self.fault_sent:
            request = self.pending.pop(0)
            if self.clock.monotonic_ns() >= request["deadline_ns"]:
                self.events.append(self.event("gripper_cancelled", request, reason="deadline"))
            else:
                request["done_ns"] = self.clock.monotonic_ns() + 1_000_000_000
                self.active = request
                self.ever_started = True
                self.started.append((request["request_id"], self.clock.monotonic_ns()))
                self.events.append(self.event("gripper_started", request))
        events, self.events = self.events, []
        return events

    def cancel_pending(self, *, hold=False):
        self.cancel_calls.append((self.clock.monotonic_ns(), hold))
        self.trace.append("worker_cancel")
        for request in self.pending:
            self.events.append(self.event("gripper_cancelled", request, reason="cancelled"))
        self.pending.clear()
        return "hold" if hold and self.ever_started else None

    def close(self, *, hold=True, timeout_s=None):
        self.trace.append("worker_close")
        self.cancel_pending(hold=hold)
        self.closed = True
        if self.close_error:
            raise RuntimeError("synthetic worker shutdown timeout")
        if self.active is not None:
            self.clock.sleep(max(0, (self.active["done_ns"] - self.clock.monotonic_ns()) / 1e9))
            self.events.append(self.event("gripper_completed", self.active))
            self.active = None
        if hold and self.ever_started:
            request = {"kind": "hold", "request_id": "final-hold"}
            self.events.extend([self.event("gripper_started", request),
                                self.event("gripper_completed", request)])
        events, self.events = self.events, []
        return events


class LoopRobot(SimulatedRobot):
    def __init__(self, clock, trace, *, motion=True, async_required=True):
        super().__init__(motion_enabled=motion)
        self.clock, self.trace = clock, trace
        self.async_required = async_required
        self.sent_times = []

    def read(self, now_ns=None):
        return super().read(self.clock.monotonic_ns())

    def send_joint(self, joints):
        self.sent_times.append(self.clock.monotonic_ns())
        super().send_joint(joints)

    def set_gripper(self, position):
        raise AssertionError("The slow gripper setter must never run in the live loop")

    def stop(self):
        self.trace.append("arm_stop")
        super().stop()

    def stop_all(self):
        if self.async_required:
            raise AssertionError("The synchronous gripper hold must never run in the live loop")
        self.stop()

    def close(self):
        self.trace.append("robot_close")
        super().close()


class LoopSource:
    def __init__(self, config, clock, *, ab=None, invalid_at=None,
                 fault_at=None, interrupt_at=None):
        self.clock = clock
        self.q = matrix_to_quat(np.asarray(config["alignment"]["tool_axes_in_controller"]).T)
        self.ab = {8: "b"} if ab is None else ab
        self.invalid_at, self.fault_at, self.interrupt_at = invalid_at, fault_at, interrupt_at
        self.i = 0
        self.closed = False
        self.read_times = []

    def connect(self):
        pass

    def read(self):
        self.i += 1
        self.read_times.append(self.clock.monotonic_ns())
        if self.i == self.interrupt_at:
            raise KeyboardInterrupt()
        if self.i == self.fault_at:
            raise RuntimeError("synthetic input failure")
        if self.i == self.invalid_at:
            raise ValueError("synthetic tracking loss")
        position = [.2 + max(0, self.i - 5) * .0001, .5, -.3]
        return SimpleNamespace(timestamp_ns=self.i * 20_000_000,
            right_pose=np.r_[position, self.q[1:], self.q[0]],
            right_grip=float(self.i >= 5), right_trigger=float(self.i == 3),
            right_a=self.ab.get(self.i) == "a", right_b=self.ab.get(self.i) == "b")

    def close(self):
        self.closed = True


class AsyncGripperRuntimeTests(unittest.TestCase):
    def exercise(self, *, motion=True, gripper=True, arm=True, duration=1.5,
                 budget=10, ab=None, invalid_at=None, fault_at=None,
                 interrupt_at=None, worker_fault_at=None, close_error=False, workspace=None):
        config = deepcopy(load_config())
        config["control"].update(arm_enabled=arm, gripper_enabled=gripper, motion_budget_s=budget)
        config["safety"]["axes_confirmed"] = config["safety"]["emergency_stop_confirmed"] = True
        config["safety"]["workspace"] = deepcopy(workspace) if workspace is not None else {
            axis: {"min": -1, "max": 1} for axis in "xyz"}
        clock, trace = VirtualClock(), []
        source = LoopSource(config, clock, ab=ab, invalid_at=invalid_at,
                            fault_at=fault_at, interrupt_at=interrupt_at)
        robot = LoopRobot(clock, trace, motion=motion, async_required=motion and gripper)
        worker = SlowWorker(clock, trace, fault_at=worker_fault_at, close_error=close_error)
        worker.source = source
        hardware = SimpleNamespace(InputUnavailable=ValueError,
            RealManBackend=lambda robot_config, motion_enabled, **kwargs: robot, XrSource=lambda: source)
        error, result = None, None
        with tempfile.TemporaryDirectory() as directory:
            config["recording"]["root"] = directory
            with patch.dict("sys.modules", {"teleop_toolkit.hardware": hardware}), \
                 patch("teleop_toolkit.runtime.GripperWorker", return_value=worker) as factory, \
                 patch("builtins.input", return_value="OK"), \
                 patch("sys.stdout", new_callable=io.StringIO), \
                 patch("teleop_toolkit.runtime.time.monotonic", side_effect=clock.monotonic), \
                 patch("teleop_toolkit.runtime.time.monotonic_ns", side_effect=clock.monotonic_ns), \
                 patch("teleop_toolkit.runtime.time.sleep", side_effect=clock.sleep):
                try:
                    result = run_live(config, enable_motion=motion, seconds=duration)
                except RuntimeError as exc:
                    error = str(exc)
            path = next(Path(directory).glob("session-*"))
            metadata = json.loads((path / "session.json").read_text())
            rows = [json.loads(line) for line in (path / "states.jsonl").read_text().splitlines()]
            events = [json.loads(line) for line in (path / "events.jsonl").read_text().splitlines()]
        return SimpleNamespace(result=result, error=error, metadata=metadata, rows=rows, events=events,
            robot=robot, source=source, worker=worker, factory=factory, clock=clock, trace=trace)

    def test_one_second_gripper_call_keeps_fifty_hz_input_and_arm_dispatch(self):
        trial = self.exercise()
        self.assertIsNone(trial.error)
        self.assertEqual(trial.result["result"], "duration_limit")
        self.assertGreaterEqual(len(trial.source.read_times), 70)
        self.assertLessEqual(max(np.diff(trial.source.read_times)), 20_000_001)
        self.assertGreater(len(trial.robot.sent_times), 60)
        self.assertLessEqual(max(np.diff(trial.robot.sent_times)), 20_000_001)
        self.assertEqual(trial.metadata["gripper_tx"], 1)
        completed = [e for e in trial.events if e["event"] == "gripper_completed" and e["kind"] == "move"]
        started = [e for e in trial.events if e["event"] == "gripper_started" and e["kind"] == "move"]
        self.assertEqual(len(started), 1)
        self.assertEqual(len(completed), 1)
        self.assertGreaterEqual(completed[0]["pc_monotonic_ns"] - started[0]["pc_monotonic_ns"], 1_000_000_000)
        before_ack = [r for r in trial.rows if r["pc_monotonic_ns"] < completed[0]["pc_monotonic_ns"]]
        self.assertTrue(all(r["gripper_tx"] == 0 for r in before_ack))
        self.assertTrue(any(r.get("gripper_queued") == 1 and r["gripper_tx"] == 0 for r in before_ack))
        self.assertEqual(trial.metadata["gripper_hold_tx"], 1)

    def test_queue_deadline_allows_a_busy_gripper_call_to_finish(self):
        trial = self.exercise(duration=.4)
        self.assertIsNone(trial.error)
        request = trial.worker.requests[0]
        queued = next(e for e in trial.events if e["event"] == "gripper_queued")
        self.assertEqual(request["deadline_ns"] - queued["pc_monotonic_ns"], 3_000_000_000)

    def test_dry_run_and_disabled_gripper_never_construct_worker(self):
        for motion, gripper in ((False, True), (True, False)):
            with self.subTest(motion=motion, gripper=gripper):
                trial = self.exercise(motion=motion, gripper=gripper, duration=.4)
                self.assertIsNone(trial.error)
                trial.factory.assert_not_called()
                self.assertEqual(trial.metadata["gripper_tx"], 0)
                if not motion:
                    self.assertEqual(trial.metadata["arm_tx"] + trial.metadata["stop_tx"], 0)

    def test_gripper_only_does_not_require_tcp_inside_old_arm_workspace(self):
        trial = self.exercise(arm=False, duration=.4,
            workspace={axis: {"min": 1, "max": 2} for axis in "xyz"})
        self.assertIsNone(trial.error)
        self.assertEqual(trial.metadata["arm_tx"], 0)
        self.assertEqual(trial.metadata["gripper_tx"], 1)
        self.assertEqual(trial.metadata["gripper_execution"], "independent_process")

    def test_tracking_loss_cancels_queued_gripper_without_active_arm_segment(self):
        trial = self.exercise(arm=False, ab={8: "b", 16: "a"}, invalid_at=20, duration=.5)
        self.assertIsNone(trial.error)
        self.assertEqual(trial.metadata["arm_tx"], 0)
        self.assertEqual(len(trial.worker.requests), 2)
        self.assertTrue(any(t == 100_380_000_000 and hold for t, hold in trial.worker.cancel_calls))
        self.assertEqual(len(trial.worker.started), 1)
        self.assertEqual(trial.metadata["gripper_cancelled"], 1)
        self.assertTrue(any(e["event"] == "tracking_invalidated" for e in trial.events))

    def test_budget_expiry_cancels_pending_before_another_sdk_start(self):
        trial = self.exercise(budget=.25, ab={8: "b", 16: "a"}, duration=.7)
        self.assertIsNone(trial.error)
        self.assertTrue(trial.metadata["motion_budget_exhausted"])
        deadline = trial.metadata["motion_budget_deadline_ns"]
        self.assertEqual(len(trial.worker.requests), 2)
        self.assertEqual(len(trial.worker.started), 1)
        self.assertLess(trial.worker.started[0][1], deadline)
        self.assertTrue(any(deadline <= t < 100_700_000_000 and hold for t, hold in trial.worker.cancel_calls))
        self.assertTrue(any(r["status"] == "motion_budget_exhausted" for r in trial.rows))
        self.assertEqual(trial.metadata["gripper_cancelled"], 1)

    def test_operator_end_cancels_queue_and_stops_arm_before_worker_shutdown(self):
        trial = self.exercise(ab={8: "b", 16: "a"}, interrupt_at=20, duration=None)
        self.assertIsNone(trial.error)
        self.assertEqual(trial.metadata["result"], "operator_stop")
        self.assertEqual(len(trial.worker.started), 1)
        self.assertEqual(trial.metadata["gripper_cancelled"], 1)
        self.assertLess(trial.trace.index("arm_stop"), trial.trace.index("worker_close"))
        self.assertLess(trial.trace.index("worker_close"), trial.trace.index("robot_close"))
        self.assertTrue(trial.worker.closed and trial.robot.closed and trial.source.closed)

    def test_input_fault_still_cancels_queue_and_saves_failure(self):
        trial = self.exercise(ab={8: "b", 16: "a"}, fault_at=20, duration=None)
        self.assertIn("synthetic input failure", trial.error)
        self.assertEqual(trial.metadata["result"], "fault")
        self.assertEqual(trial.metadata["gripper_cancelled"], 1)
        self.assertGreater(trial.metadata["stop_tx"], 0)
        self.assertTrue(trial.worker.closed and trial.robot.closed and trial.source.closed)

    def test_background_sdk_failure_is_recorded_and_stops_arm(self):
        trial = self.exercise(worker_fault_at=12)
        self.assertIn("synthetic SDK failure", trial.error)
        self.assertEqual(trial.metadata["gripper_tx"], 0)
        self.assertGreater(trial.metadata["stop_tx"], 0)
        self.assertTrue(any(e["event"] == "gripper_fault" for e in trial.events))
        self.assertTrue(trial.worker.closed and trial.robot.closed and trial.source.closed)

    def test_shutdown_timeout_does_not_skip_arm_stop_or_other_device_cleanup(self):
        trial = self.exercise(close_error=True, duration=.4)
        self.assertIn("synthetic worker shutdown timeout", trial.error)
        self.assertEqual(trial.metadata["result"], "cleanup_fault")
        self.assertGreater(trial.metadata["stop_tx"], 0)
        self.assertTrue(trial.robot.closed and trial.source.closed)

    def test_stale_dispatch_does_not_queue_gripper(self):
        clock = VirtualClock()
        worker = SlowWorker(clock, [])
        robot = LoopRobot(clock, [])
        counters = {"arm_tx": 0, "gripper_tx": 0, "stop_tx": 0}
        with self.assertRaises(TimeoutError):
            dispatch(Decision("READY", "gripper_only_mode", gripper_position=1),
                robot, "joint", True, counters, fresh_check=lambda: False,
                gripper_worker=worker, gripper_deadline_ns=clock.monotonic_ns() + 200_000_000)
        self.assertFalse(worker.requests)
        self.assertEqual(counters["gripper_tx"], 0)

    def test_hold_acknowledgement_is_not_counted_as_an_operator_command(self):
        counters = {"arm_tx": 0, "gripper_tx": 0, "stop_tx": 0}
        events = [{"event": event, "kind": "hold", "request_id": 3}
                  for event in ("gripper_started", "gripper_completed")]
        collect_gripper_events(None, counters, events=events)
        self.assertEqual(counters["gripper_tx"], 0)
        self.assertEqual(counters["gripper_hold_tx"], 1)
        self.assertEqual(counters["gripper_hold_attempts"], 1)


if __name__ == "__main__":
    unittest.main()
