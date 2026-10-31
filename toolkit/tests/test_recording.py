"""Recording lifecycle regressions using files and fake encoders only."""
from __future__ import annotations

import json
from pathlib import Path
import tempfile
import threading
import unittest

from teleop_toolkit.recording import SessionRecorder


class RecordingLifecycleTests(unittest.TestCase):
    def test_slow_encoding_cannot_commit_after_close(self):
        """A writer outliving shutdown must not append to the closed index."""
        with tempfile.TemporaryDirectory() as directory:
            recorder = SessionRecorder(directory, {"simulation": True})
            recorder._open_index()
            started, finish = threading.Event(), threading.Event()
            errors = []

            def slow_writer(path):
                started.set()
                if not finish.wait(8):
                    raise TimeoutError("test encoder did not resume")
                Path(path).write_bytes(b"fake JPEG payload for lifecycle test")

            def worker():
                try:
                    recorder._write_frame(slow_writer, 100, 200, synthetic=True)
                except BaseException as exc:
                    errors.append(exc)

            thread = threading.Thread(target=worker, daemon=True)
            recorder.thread = thread
            thread.start()
            try:
                self.assertTrue(started.wait(1), "fake encoder did not start")
                recorder.close(result="completed")
                self.assertTrue(thread.is_alive(), "test must exercise a writer surviving close")
                metadata_before = json.loads((recorder.path / "session.json").read_text())
                finish.set()
                thread.join(timeout=2)
                self.assertFalse(thread.is_alive(), "encoder should finish after being released")
                self.assertEqual(errors, [], "late encoder must not write the closed index")
                self.assertEqual(list((recorder.path / "frames").glob("*.jpg")), [],
                                 "a frame omitted from the index must not become a formal JPEG")
                self.assertEqual((recorder.path / "frames" / "index.jsonl").read_text(), "")
                metadata_after = json.loads((recorder.path / "session.json").read_text())
                self.assertEqual(metadata_before, metadata_after, "closed session metadata must be stable")
                self.assertEqual(metadata_after["frames"], 0)
                self.assertEqual(metadata_after["result"], "recording_fault")
                self.assertTrue(metadata_after["camera_error"], "shutdown timeout must be explicit")
            finally:
                finish.set()
                thread.join(timeout=2)
                recorder.close()

    def test_encoding_does_not_block_robot_state_recording(self):
        """Control telemetry stays writable while image encoding is stalled."""
        with tempfile.TemporaryDirectory() as directory:
            recorder = SessionRecorder(directory, {"simulation": True})
            recorder._open_index()
            started, finish, state_saved = threading.Event(), threading.Event(), threading.Event()
            errors = []

            def slow_writer(path):
                started.set()
                if not finish.wait(5):
                    raise TimeoutError("test encoder did not resume")
                Path(path).write_bytes(b"fake JPEG payload for lifecycle test")

            def encoder():
                try:
                    recorder._write_frame(slow_writer, 100, 200, synthetic=True)
                except BaseException as exc:
                    errors.append(exc)

            def state_writer():
                try:
                    recorder.state({"pc_monotonic_ns": 300, "joint_deg": [0] * 6})
                    state_saved.set()
                except BaseException as exc:
                    errors.append(exc)

            thread = threading.Thread(target=encoder, daemon=True)
            state_thread = threading.Thread(target=state_writer, daemon=True)
            thread.start()
            try:
                self.assertTrue(started.wait(1))
                state_thread.start()
                self.assertTrue(state_saved.wait(1), "slow image encoder held the control telemetry lock")
                self.assertEqual(recorder.row_count, 1)
                finish.set()
                thread.join(timeout=2)
                state_thread.join(timeout=2)
                self.assertEqual(errors, [])
                self.assertEqual(recorder.frame_count, 1)
                recorder.close(result="completed")
                rows = [json.loads(line) for line in (recorder.path / "states.jsonl").read_text().splitlines()]
                self.assertEqual(len(rows), 1)
                self.assertIsNone(rows[0]["camera_frame"], "unfinished encoding is not an available image")
            finally:
                finish.set()
                thread.join(timeout=2)
                if state_thread.ident is not None:
                    state_thread.join(timeout=2)
                recorder.close()


if __name__ == "__main__":
    unittest.main()
