"""Real spawn/shutdown tests using an importable fake SDK driver, no devices."""
import json
import multiprocessing as mp
import os
from pathlib import Path
import tempfile
import time
import unittest
from unittest.mock import patch

from teleop_toolkit.gripper_worker import GripperWorker


class ShutdownDriver:
    """Only the child writes this trace; parent reads after quiescent close."""

    def __init__(self, config):
        self.config = config
        self.calls = 0

    def trace(self, event, **values):
        with Path(self.config["trace_path"]).open("a", encoding="utf-8") as stream:
            stream.write(json.dumps({"event": event, "pid": os.getpid(),
                                     "timestamp_ns": time.monotonic_ns(), **values}) + "\n")

    def connect(self):
        self.trace("connected")
        return {"simulation": True, "state": self.read_state()}

    def read_state(self):
        self.trace("read_state")
        return {"enable_state": 1, "status": 1, "error": 0, "actpos": 321}

    def set_position(self, position):
        self.calls += 1
        self.trace("sdk_call_started", position=position, call=self.calls)
        if self.calls == 1:
            if self.config.get("die_on_command"):
                os._exit(29)
            if self.config.get("hang_on_command"):
                while True:
                    time.sleep(.1)
            time.sleep(self.config.get("command_delay_s", 0))
            if self.config.get("fail_first_command"):
                self.trace("sdk_call_failed", position=position)
                raise RuntimeError("synthetic command reached controller then failed")
        self.trace("sdk_call_completed", position=position, call=self.calls)

    def close(self):
        self.trace("disconnected")
        if self.config.get("disconnect_error"):
            raise RuntimeError("synthetic disconnect failure")


class GripperWorkerShutdownTests(unittest.TestCase):
    def setUp(self):
        self.directory = tempfile.TemporaryDirectory()
        self.trace_path = Path(self.directory.name) / "driver.jsonl"
        self.workers = []

    def tearDown(self):
        for worker in self.workers:
            if not worker._closed:
                worker.close(hold=True, timeout_s=.3)
        self.directory.cleanup()

    def worker(self, *, motion_enabled=True, **settings):
        config = {"ip": "no-device.invalid", "port": 8080,
                  "trace_path": str(self.trace_path), **settings}
        worker = GripperWorker(config, motion_enabled=motion_enabled,
            startup_timeout_s=3, shutdown_timeout_s=2, command_timeout_s=3,
            _driver_factory=ShutdownDriver)
        self.workers.append(worker)
        return worker

    def until(self, worker, predicate, timeout=3):
        events = []
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            events.extend(worker.poll())
            if predicate(events):
                return events
            time.sleep(.005)
        self.fail(f"Worker did not reach expected state: {events!r}")

    def trace(self):
        return [json.loads(line) for line in self.trace_path.read_text().splitlines()]

    def assert_quiescent(self, worker, pid):
        self.assertTrue(worker._closed)
        self.assertNotIn(pid, [child.pid for child in mp.active_children()])

    def test_construct_and_disabled_start_do_not_create_process_or_driver(self):
        with patch("teleop_toolkit.gripper_worker.mp.get_context") as context:
            worker = self.worker(motion_enabled=False)
            self.assertIsNone(worker.process)
            with self.assertRaises(PermissionError):
                worker.start()
            self.assertEqual(worker.close(), [])
            context.assert_not_called()
        self.assertFalse(self.trace_path.exists())

    def test_sdk_failure_after_start_attempts_feedback_hold_before_disconnect(self):
        worker = self.worker(fail_first_command=True)
        worker.start()
        pid = worker.process.pid
        request_id = worker.submit(1, deadline_ns=time.monotonic_ns() + 2_000_000_000)
        events = self.until(worker, lambda rows: any(e["event"] == "gripper_fault" for e in rows))
        events.extend(worker.close(hold=True))
        trace = self.trace()
        positions = [e["position"] for e in trace if e["event"] == "sdk_call_started"]
        self.assertEqual(positions, [1, 321])
        self.assertEqual(trace[-1]["event"], "disconnected")
        self.assertTrue(any(e["event"] == "gripper_completed" and e.get("kind") == "hold" for e in events))
        self.assertFalse(any(e["event"] == "gripper_completed" and e.get("request_id") == request_id for e in events))
        self.assert_quiescent(worker, pid)

    def test_close_waits_for_inflight_move_then_holds_then_disconnects(self):
        worker = self.worker(command_delay_s=.15)
        worker.start()
        pid = worker.process.pid
        worker.submit(1, deadline_ns=time.monotonic_ns() + 2_000_000_000)
        events = self.until(worker, lambda rows: any(e["event"] == "gripper_started" and e.get("kind") == "move" for e in rows))
        events.extend(worker.close(hold=True))
        trace = self.trace()
        starts = [e for e in trace if e["event"] == "sdk_call_started"]
        finishes = [e for e in trace if e["event"] == "sdk_call_completed"]
        self.assertEqual([e["position"] for e in starts], [1, 321])
        self.assertEqual([e["position"] for e in finishes], [1, 321])
        self.assertLess(finishes[0]["timestamp_ns"], starts[1]["timestamp_ns"])
        self.assertEqual(trace[-1]["event"], "disconnected")
        self.assertTrue(any(e["event"] == "gripper_closed" and e["clean"] for e in events))
        self.assertFalse(any(e["event"] in ("gripper_fault", "gripper_shutdown_timeout") for e in events))
        self.assert_quiescent(worker, pid)

    def test_permanently_blocked_sdk_is_terminated_and_reported_as_timeout(self):
        worker = self.worker(hang_on_command=True)
        worker.start()
        pid = worker.process.pid
        worker.submit(1, deadline_ns=time.monotonic_ns() + 2_000_000_000)
        events = self.until(worker, lambda rows: any(e["event"] == "gripper_started" for e in rows))
        started = time.monotonic()
        events.extend(worker.close(hold=True, timeout_s=.15))
        self.assertLess(time.monotonic() - started, 1.5)
        self.assertTrue(any(e["event"] == "gripper_shutdown_timeout" for e in events))
        self.assertFalse(any(e["event"] == "gripper_closed" and e["clean"] for e in events))
        self.assert_quiescent(worker, pid)

    def test_unexpected_child_death_cannot_be_reported_as_clean_shutdown(self):
        worker = self.worker(die_on_command=True)
        worker.start()
        pid = worker.process.pid
        worker.submit(1, deadline_ns=time.monotonic_ns() + 2_000_000_000)
        events = self.until(worker, lambda rows: any(e["event"] == "gripper_fault" for e in rows))
        events.extend(worker.close(hold=True))
        self.assertTrue(any(e["event"] == "gripper_fault" for e in events))
        self.assertFalse(any(e["event"] == "gripper_closed" and e["clean"] for e in events))
        self.assert_quiescent(worker, pid)

    def test_disconnect_failure_is_a_fault_even_without_operator_command(self):
        worker = self.worker(disconnect_error=True)
        worker.start()
        pid = worker.process.pid
        events = worker.close(hold=False)
        self.assertTrue(any(e["event"] == "gripper_fault" and "disconnect" in e.get("error", "").lower() for e in events))
        self.assertFalse(any(e["event"] == "gripper_closed" and e["clean"] for e in events))
        self.assert_quiescent(worker, pid)


if __name__ == "__main__":
    unittest.main()
