"""Bounded, ordered JSONL telemetry writes outside the control thread."""
from __future__ import annotations

import json
import queue
import threading
import time


class AsyncTelemetryWriter:
    """Own the streams until the queue is drained or a visible IO fault occurs.

    Admission never waits for disk. A full queue latches a recording fault;
    runtime stops motion rather than silently presenting a partial log as valid.
    Actuator and SDK calls never run in this worker.
    """

    def __init__(self, streams, *, queue_size=2048):
        if type(queue_size) is not int or not 1 <= queue_size <= 8192:
            raise ValueError("telemetry queue_size must be an integer from 1 to 8192")
        self.streams = streams
        self.queue = queue.Queue(maxsize=queue_size)
        self.stopping = threading.Event()
        self.error = None
        self.enqueued = self.written = self.rejected = 0
        self.thread = threading.Thread(target=self._run, name="teleop-telemetry", daemon=True)
        self.thread.start()

    def submit(self, channel, snapshot):
        if self.error or self.stopping.is_set():
            self.rejected += 1
            return False
        try:
            self.queue.put_nowait((channel, snapshot))
        except queue.Full:
            self.error = "telemetry queue is full; recording is incomplete"
            self.rejected += 1
            return False
        self.enqueued += 1
        return True

    def _run(self):
        try:
            while not self.stopping.is_set() or not self.queue.empty():
                try:
                    channel, snapshot = self.queue.get(timeout=.05)
                except queue.Empty:
                    continue
                stream = self.streams[channel]
                snapshot = dict(snapshot, log_write_started_ns=time.monotonic_ns())
                stream.write(json.dumps(snapshot, ensure_ascii=False, allow_nan=False) + "\n")
                self.written += 1
                if channel == "events" or self.written % 25 == 0:
                    stream.flush()
        except Exception as exc:
            self.error = f"{type(exc).__name__}: {exc}"
        finally:
            for stream in self.streams.values():
                try:
                    stream.close()
                except Exception as exc:
                    self.error = self.error or f"{type(exc).__name__}: {exc}"

    def close(self):
        self.stopping.set()
        self.thread.join(timeout=2.)
        if self.thread.is_alive():
            self.error = self.error or "telemetry worker did not finish within 2 seconds"
        return dict(async_enabled=True, error=self.error, enqueued=self.enqueued,
                    written=self.written, rejected=self.rejected,
                    incomplete_records=self.enqueued - self.written + self.rejected,
                    worker_finished=not self.thread.is_alive())
