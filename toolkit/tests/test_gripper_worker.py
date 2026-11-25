"""Real spawned workers with a pure Python driver; no SDK or network access."""
import os
import signal
import threading
import time
import unittest

from teleop_toolkit.gripper_worker import GripperWorker


class FakeDriver:
    def __init__(self, config):
        self.config = config
        self.position = 500
        self.sent = []

    def connect(self):
        return {"fake": True, "pid": os.getpid(),
                "sigint_ignored": signal.getsignal(signal.SIGINT) == signal.SIG_IGN}

    def read_state(self):
        return {"enable_state": 1, "status": 1, "error": 0,
                "actpos": self.position, "sent": list(self.sent)}

    def set_position(self, position):
        time.sleep(self.config.get("delay_s", .15))
        self.position = position
        self.sent.append(position)

    def close(self):
        pass


class ClosedGripperDriver(FakeDriver):
    def __init__(self, config):
        super().__init__(config)
        self.position = -4

    def read_state(self):
        return dict(super().read_state(), mode=2)


class GripperWorkerTests(unittest.TestCase):
    def setUp(self):
        self.workers = []

    def tearDown(self):
        for worker in self.workers:
            worker.close(hold=False, timeout_s=.5)

    def worker(self, *, delay_s=.15, command_timeout_s=2, queue_size=4):
        worker = GripperWorker({"delay_s": delay_s}, _driver_factory=FakeDriver,
            command_timeout_s=command_timeout_s, queue_size=queue_size)
        self.workers.append(worker)
        metadata = worker.start()
        self.assertTrue(metadata["fake"])
        self.assertNotEqual(metadata["pid"], os.getpid())
        self.assertTrue(metadata["sigint_ignored"])
        return worker

    def until(self, worker, predicate, *, timeout=3):
        events = []
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            events.extend(worker.poll())
            if predicate(events):
                return events
            time.sleep(.003)
        self.fail(f"Expected worker event missing: {events!r}")

    @staticmethod
    def has(events, name, request_id):
        return any(e["event"] == name and e.get("request_id") == request_id for e in events)

    def test_slow_sdk_call_keeps_submit_and_poll_responsive(self):
        worker = self.worker(delay_s=.25)
        start = time.monotonic()
        request = worker.submit(100, deadline_ns=time.monotonic_ns() + 2_000_000_000)
        self.assertLess(time.monotonic() - start, .1)
        events = self.until(worker, lambda rows: self.has(rows, "gripper_started", request))
        self.assertFalse(self.has(events, "gripper_completed", request))
        for _ in range(20):
            start = time.monotonic()
            events.extend(worker.poll())
            self.assertLess(time.monotonic() - start, .05)
        events.extend(self.until(worker, lambda rows: self.has(rows, "gripper_completed", request)))
        action_events = [e["event"] for e in events if e.get("request_id") == request]
        self.assertEqual(action_events, ["gripper_queued", "gripper_started", "gripper_completed"])
        completed = next(e for e in events if e["event"] == "gripper_completed")
        self.assertGreaterEqual(completed["elapsed_ms"], 240)
        self.assertEqual(completed["sdk_return_code"], 0)

    def test_feedback_hold_uses_one_when_mode_reports_closed(self):
        worker = GripperWorker({"delay_s": .02}, _driver_factory=ClosedGripperDriver)
        self.workers.append(worker)
        worker.start()
        opening = worker.submit(400, deadline_ns=time.monotonic_ns()+2_000_000_000)
        self.until(worker, lambda rows: self.has(rows, "gripper_completed", opening))
        hold = worker.submit_hold()
        events = self.until(worker, lambda rows: self.has(rows, "gripper_completed", hold))
        sent = next(row for row in events if row["event"] == "gripper_started" and row["request_id"] == hold)
        self.assertEqual(sent["position"], 1)

    def test_queued_move_expiring_during_inflight_call_is_never_started(self):
        worker = self.worker(delay_s=.2)
        first = worker.submit(100, deadline_ns=time.monotonic_ns() + 2_000_000_000)
        events = self.until(worker, lambda rows: self.has(rows, "gripper_started", first))
        second = worker.submit(200, deadline_ns=time.monotonic_ns() + 30_000_000)
        events.extend(self.until(worker, lambda rows: self.has(rows, "gripper_cancelled", second)))
        self.assertTrue(self.has(events, "gripper_completed", first))
        self.assertFalse(self.has(events, "gripper_started", second))
        self.assertFalse(self.has(events, "gripper_completed", second))

    def test_epoch_cancel_discards_queued_move_and_prioritizes_feedback_hold(self):
        worker = self.worker(delay_s=.1)
        first = worker.submit(100, deadline_ns=time.monotonic_ns() + 2_000_000_000)
        events = self.until(worker, lambda rows: self.has(rows, "gripper_started", first))
        discarded = worker.submit(200, deadline_ns=time.monotonic_ns() + 2_000_000_000)
        start = time.monotonic()
        hold = worker.cancel_pending(hold=True)
        self.assertLess(time.monotonic() - start, .05)
        third = worker.submit(300, deadline_ns=time.monotonic_ns() + 2_000_000_000)
        events.extend(self.until(worker, lambda rows: self.has(rows, "gripper_completed", third)))
        self.assertTrue(self.has(events, "gripper_cancelled", discarded))
        self.assertFalse(self.has(events, "gripper_started", discarded))
        starts = [(e["request_id"], e["position"]) for e in events if e["event"] == "gripper_started"]
        self.assertEqual(starts, [(first, 100), (hold, 100), (third, 300)])

    def test_parent_command_timeout_is_visible_and_does_not_block_cancellation(self):
        worker = self.worker(delay_s=.25, command_timeout_s=.05)
        request = worker.submit(100, deadline_ns=time.monotonic_ns() + 2_000_000_000)
        events = self.until(worker, lambda rows: any(e.get("reason") == "command_timeout" for e in rows))
        self.assertTrue(self.has(events, "gripper_started", request))
        worker.cancel_pending(hold=True)
        with self.assertRaises(RuntimeError):
            worker.submit(200, deadline_ns=time.monotonic_ns() + 2_000_000_000)
        events.extend(worker.close(hold=True, timeout_s=1.5))
        self.assertTrue(any(e["event"] == "gripper_completed" and e.get("kind") == "hold" for e in events))
        self.assertFalse(any(e["event"] == "gripper_shutdown_timeout" for e in events))

    def test_stuck_control_mutex_cannot_make_cancel_or_close_wait_forever(self):
        worker = self.worker()
        lock = worker._epoch.get_lock()
        lock.acquire()
        try:
            start = time.monotonic()
            with self.assertRaises(TimeoutError):
                worker.cancel_pending(hold=True)
            self.assertLess(time.monotonic() - start, .1)
            start = time.monotonic()
            events = worker.close(hold=True, timeout_s=.1)
            self.assertLess(time.monotonic() - start, 1.5)
            self.assertTrue(any(e["event"] == "gripper_shutdown_timeout" for e in events))
        finally:
            lock.release()

    def test_bounded_input_queue_rejects_backlog(self):
        worker = self.worker(delay_s=.25, queue_size=1)
        first = worker.submit(100, deadline_ns=time.monotonic_ns() + 2_000_000_000)
        self.until(worker, lambda rows: self.has(rows, "gripper_started", first))
        worker.submit(200, deadline_ns=time.monotonic_ns() + 2_000_000_000)
        with self.assertRaisesRegex(RuntimeError, "queue is full"):
            worker.submit(300, deadline_ns=time.monotonic_ns() + 2_000_000_000)

    def delayed_delivery_shutdown(self, *, terminate=False):
        worker = self.worker()
        worker.poll()
        entered, release = threading.Event(), threading.Event()
        original_send = worker._commands._send_bytes

        def delayed_send(data):
            entered.set()
            if not release.wait(timeout=3):
                raise RuntimeError("Test did not release the request feeder")
            original_send(data)

        # This is the real parent Queue feeder, not a simulated child queue.
        # Hold delivery until the spawned worker has already exited.
        worker._commands._send_bytes = delayed_send
        feeder = None
        try:
            request = worker.submit(100, deadline_ns=time.monotonic_ns() + 2_000_000_000)
            feeder = worker._commands._thread
            self.assertTrue(entered.wait(timeout=1))
            if terminate:
                worker.process.terminate()
                worker.process.join(timeout=1)
                self.assertFalse(worker.process.is_alive())
            events = worker.close(hold=True)
            return request, events
        finally:
            release.set()
            if feeder is not None:
                feeder.join(timeout=1)
                self.assertFalse(feeder.is_alive(), "Request feeder leaked after close")

    def test_clean_close_resolves_request_not_yet_delivered_by_parent_feeder(self):
        request, events = self.delayed_delivery_shutdown()
        action = [e for e in events if e.get("request_id") == request]
        self.assertEqual([e["event"] for e in action], ["gripper_queued", "gripper_cancelled"])
        self.assertEqual(action[-1]["reason"], "closed_before_delivery")
        self.assertTrue(any(e["event"] == "gripper_closed" and e["clean"] for e in events))
        self.assertFalse(any(e["event"] == "gripper_fault" for e in events))

    def test_abnormal_close_marks_unobserved_request_unconfirmed_not_cancelled(self):
        request, events = self.delayed_delivery_shutdown(terminate=True)
        action = [e for e in events if e.get("request_id") == request]
        self.assertEqual([e["event"] for e in action], ["gripper_queued", "gripper_fault"])
        self.assertEqual(action[-1]["outcome"], "unconfirmed")
        self.assertFalse(action[-1]["started_observed"])

    def test_abnormal_close_marks_started_request_unconfirmed(self):
        worker = self.worker(delay_s=2)
        request = worker.submit(100, deadline_ns=time.monotonic_ns() + 2_000_000_000)
        self.until(worker, lambda rows: self.has(rows, "gripper_started", request))
        worker.process.terminate()
        worker.process.join(timeout=1)
        events = worker.close(hold=True)
        action = [e for e in events if e.get("request_id") == request]
        self.assertEqual([e["event"] for e in action], ["gripper_fault"])
        self.assertEqual(action[0]["outcome"], "unconfirmed")
        self.assertTrue(action[0]["started_observed"])

    def test_close_remembers_completion_consumed_by_an_earlier_poll(self):
        worker = self.worker(delay_s=.02)
        request = worker.submit(100, deadline_ns=time.monotonic_ns() + 2_000_000_000)
        self.until(worker, lambda rows: self.has(rows, "gripper_completed", request))
        worker.process.terminate()
        worker.process.join(timeout=1)
        events = worker.close(hold=True)
        self.assertFalse(any(e.get("request_id") == request for e in events))


if __name__ == "__main__":
    unittest.main()
