"""Timestamped robot telemetry and optional asynchronous RGB capture."""
from __future__ import annotations

from datetime import datetime, timezone
from collections import deque
import json
from pathlib import Path
import threading
import time
import uuid

import numpy as np

from .timebase import TIME_SCHEMA_VERSION, clock_metadata, gripper_timing, state_timing
from .recording_paths import RECORDING_TIMEZONE, task_day_root, task_root


def jsonable(value):
    if isinstance(value, np.ndarray):
        return value.tolist()
    if isinstance(value, np.generic):
        return value.item()
    if isinstance(value, Path):
        return str(value)
    if isinstance(value, dict):
        return {str(k): jsonable(v) for k, v in value.items()}
    if isinstance(value, (list, tuple)):
        return [jsonable(v) for v in value]
    return value


def dump_line(stream, value):
    value = dict(value, log_write_started_ns=time.monotonic_ns())
    stream.write(json.dumps(jsonable(value), ensure_ascii=False, allow_nan=False) + "\n")


class SessionRecorder:
    def __init__(self, root, metadata, camera_config=None, *, episode_config=None,
                 telemetry_config=None, task_name=None):
        episode_config = episode_config or {}
        self.states_only_while_recording = episode_config.get("states_only_while_recording", False)
        if type(self.states_only_while_recording) is not bool:
            raise ValueError("recording.episodes.states_only_while_recording must be a boolean")
        if self.states_only_while_recording and not episode_config.get("enabled", False):
            raise ValueError("Manual state recording requires enabled episodes")
        started = datetime.now(timezone.utc)
        stamp = started.strftime("%Y%m%dT%H%M%S")
        task_path = task_root(root, task_name)
        day = started.astimezone(RECORDING_TIMEZONE).date()
        parent = task_day_root(task_path, day) if task_name is not None else task_path
        self.path = parent / f"session-{stamp}-{uuid.uuid4().hex[:8]}"
        self.path.mkdir(parents=True, exist_ok=False)
        self.metadata = dict(metadata, schema_version=1, started_utc=started.isoformat(),
                             started_monotonic_ns=time.monotonic_ns(),
                             time_basis="PC monotonic_ns; UTC is a separate wall-clock label", hardware_synchronized=False)
        if task_name is not None:
            self.metadata.update(task_name=task_name, task_root=str(task_path),
                                 recording_date=day.isoformat(), recording_timezone=RECORDING_TIMEZONE.key)
        self.metadata["recording_clock"] = clock_metadata(self.metadata["started_monotonic_ns"])
        self.metadata["state_recording_scope"] = ("manual_camera_episode"
            if self.states_only_while_recording else "entire_session")
        self.states = (self.path / "states.jsonl").open("w", encoding="utf-8")
        self.events = (self.path / "events.jsonl").open("w", encoding="utf-8")
        self.telemetry = None
        if (telemetry_config or {}).get("async", False):
            from .telemetry import AsyncTelemetryWriter
            self.telemetry = AsyncTelemetryWriter({"states": self.states, "events": self.events},
                queue_size=telemetry_config.get("queue_size", 2048))
        self.camera_config = camera_config or {"enabled": False}
        self.camera = self.thread = self.index = None
        self.camera_error = None
        self.latest_frame = None
        self.recent_frames = deque(maxlen=90)
        self.stop_event = threading.Event()
        self.lock = threading.Lock()
        self.io_lock = threading.Lock()
        self.frame_count = self.row_count = 0
        self.discarded_state_rows = 0
        self.first_state_timestamp_ns = self.last_state_timestamp_ns = None
        self.closed = False
        self.episodes = None
        self.episode_error = None
        if episode_config and episode_config.get("enabled", False):
            from .episode_recording import EpisodeRecorder

            self.metadata["recording_input"] = {
                "platform": episode_config.get("input_platform", "pico4u"),
                "headset_model": "PICO4U", "model_source": "operator_reported",
                "adapter": "xrobotoolkit_sdk", "left_pose_controls_robot": False,
                "left_physical_button_validation": "pending_operator_readback",
                "episode_start_gesture": "left Trigger rising edge while idle",
                "episode_stop_gesture": "left Trigger rising edge while starting or recording",
                "held_trigger_repeats": False,
                "episode_stop_behavior": ("stop arm; record stop tail; save and exit"
                    if episode_config.get("stop_session_on_trigger", False) else "save episode and continue session"),
            }
            self.episodes = EpisodeRecorder(episode_config, self.path / "episodes", self.metadata)
        self._save_metadata()

    def _save_metadata(self):
        temp = self.path / "session.json.tmp"
        temp.write_text(json.dumps(jsonable(self.metadata), ensure_ascii=False, indent=2, allow_nan=False) + "\n", encoding="utf-8")
        temp.replace(self.path / "session.json")

    def _open_index(self):
        if self.index is None:
            (self.path / "frames").mkdir(exist_ok=True)
            self.index = (self.path / "frames" / "index.jsonl").open("w", encoding="utf-8")

    def start_camera(self):
        if not self.camera_config.get("enabled"):
            return
        # Optional dependency is loaded only by an explicitly enabled camera.
        import cv2

        config = self.camera_config
        self.camera = cv2.VideoCapture(config["source"])
        if not self.camera.isOpened():
            self.camera.release()
            self.camera = None
            raise RuntimeError(f"无法打开相机 {config['source']!r}")
        self.camera.set(cv2.CAP_PROP_FRAME_WIDTH, int(config["width"]))
        self.camera.set(cv2.CAP_PROP_FRAME_HEIGHT, int(config["height"]))
        self.camera.set(cv2.CAP_PROP_FPS, float(config["fps"]))
        self._open_index()
        self.thread = threading.Thread(target=self._camera_loop, name="teleop-camera", daemon=True)
        self.thread.start()

    def _write_frame(self, writer, started_ns, finished_ns, *, synthetic=False):
        with self.lock:
            number = self.frame_count
        filename = f"frames/{number:08d}.jpg"
        temporary = self.path / "frames" / f".pending-{number:08d}.jpg"
        # Encoding and disk IO must never hold the lock used by the control loop.
        try:
            if self.stop_event.is_set():
                return
            writer(temporary)
            with self.io_lock:
                if self.stop_event.is_set() or self.closed:
                    return
                temporary.replace(self.path / filename)
                row = {"frame_id": number, "file": filename, "read_started_ns": started_ns,
                       "read_finished_ns": finished_ns, "timestamp_ns": (started_ns + finished_ns) // 2,
                       "synthetic": synthetic, "timestamp_source": "PC read interval midpoint"}
                dump_line(self.index, row)
                self.index.flush()
                with self.lock:
                    self.latest_frame = row
                    self.recent_frames.append(row)
                    self.frame_count += 1
        finally:
            temporary.unlink(missing_ok=True)

    def _camera_loop(self):
        import cv2

        period = 1 / float(self.camera_config["fps"])
        try:
            while not self.stop_event.is_set():
                started_ns = time.monotonic_ns()
                ok, frame = self.camera.read()
                finished_ns = time.monotonic_ns()
                if self.stop_event.is_set():
                    break
                if not ok or frame is None:
                    raise RuntimeError("相机读取失败")

                def writer(path):
                    if not cv2.imwrite(str(path), frame):
                        raise OSError(f"图像写入失败: {path}")

                self._write_frame(writer, started_ns, finished_ns)
                self.stop_event.wait(max(0, period - (time.monotonic_ns() - started_ns) / 1e9))
        except Exception as exc:
            self.camera_error = f"{type(exc).__name__}: {exc}"
        finally:
            # The reader owns the capture object. Never release it concurrently
            # from another thread while a native read may still be in progress.
            if self.camera is not None:
                try:
                    self.camera.release()
                except Exception as exc:
                    self.camera_error = self.camera_error or f"camera release failed: {exc}"

    def synthetic_frame(self, number, timestamp_ns):
        from PIL import Image, ImageDraw

        self._open_index()
        image = Image.new("RGB", (320, 180), (22, 30, 45))
        draw = ImageDraw.Draw(image)
        draw.text((12, 12), "SIMULATION / NO HARDWARE", fill=(255, 180, 80))
        draw.text((12, 36), f"frame {number}", fill="white")
        x = 30 + (number * 7) % 240
        draw.ellipse((x - 10, 100 - 10, x + 10, 100 + 10), fill=(80, 210, 180))
        self._write_frame(lambda path: image.save(path, "JPEG"), timestamp_ns, timestamp_ns, synthetic=True)

    def event(self, event, timestamp_ns=None):
        row = dict(event, pc_monotonic_ns=time.monotonic_ns() if timestamp_ns is None else timestamp_ns)
        row["log_submitted_ns"] = time.monotonic_ns()
        if self.telemetry is not None:
            self.telemetry.submit("events", jsonable(row))
        else:
            dump_line(self.events, row)
            self.events.flush()

    @property
    def telemetry_error(self):
        return None if self.telemetry is None else self.telemetry.error

    def state(self, row):
        state_time = row.get("state_timestamp_ns", row["pc_monotonic_ns"])
        if self.states_only_while_recording:
            try:
                # Buttons must remain observable while idle, including in the
                # read-only entry where this is the only input observation.
                self.episodes.observe_controls(row.get("left_controls"))
                status = self.episodes.status
            except Exception as exc:
                self.episode_error = f"{type(exc).__name__}: {exc}"
                self.discarded_state_rows += 1
                return
            start = status.get("actual_start_ns")
            valid_time = (isinstance(state_time, (int, np.integer))
                          and not isinstance(state_time, bool) and state_time > 0)
            if (status.get("state") != "RECORDING" or not isinstance(start, int)
                    or not valid_time or state_time < start):
                # Filter BEFORE async queue admission: no pre-recording rows
                # can arrive later from the writer, and no truncation is needed.
                self.discarded_state_rows += 1
                return
            if self.first_state_timestamp_ns is None:
                self.first_state_timestamp_ns = int(state_time)
            self.last_state_timestamp_ns = int(state_time)
        with self.lock:
            frame = next((dict(frame) for frame in reversed(self.recent_frames)
                          if frame["timestamp_ns"] <= state_time), None)
        row = dict(row)
        row["time_schema_version"] = TIME_SCHEMA_VERSION
        row["session_state_index"] = self.row_count
        row.setdefault("state_timing", state_timing(row))
        row.setdefault("gripper_timing", gripper_timing(row.get("gripper")))
        row["log_submitted_ns"] = time.monotonic_ns()
        row["camera_frame"] = frame
        if frame is not None:
            row["camera_age_ms"] = (state_time - frame["timestamp_ns"]) / 1e6
        row["log_delay_ms"] = (row["pc_monotonic_ns"] - state_time) / 1e6
        if self.camera_config.get("enabled"):
            maximum_age_ms = max(200.0, 3000.0 / self.camera_config["fps"])
            if frame is None or row["camera_age_ms"] > maximum_age_ms:
                row["demonstration_valid"] = False
                row["image_pairing_status"] = "no_recent_image"
            else:
                row["image_pairing_status"] = "recent_PC_timestamp_only"
        if self.telemetry is not None:
            self.telemetry.submit("states", jsonable(row))
        else:
            dump_line(self.states, row)
        self.row_count += 1
        if self.telemetry is None and self.row_count % 25 == 0:
            self.states.flush()
        if self.episodes is not None:
            try:
                self.episodes.observe(row, row.get("left_controls"))
            except Exception as exc:
                # Episode faults are visible data faults, not robot commands.
                # Existing motion/stop policy remains owned by runtime.
                self.episode_error = f"{type(exc).__name__}: {exc}"

    @property
    def episode_status(self):
        if self.episodes is None:
            return None
        status = dict(self.episodes.status)
        if self.episode_error:
            status["error"] = self.episode_error
        return status

    def close(self, **summary):
        if self.closed:
            return
        if self.episodes is not None:
            try:
                self.episodes.close(reason=summary.get("result", "operator_stop"))
            except Exception as exc:
                self.episode_error = f"{type(exc).__name__}: {exc}"
            self.metadata["episode_recording"] = self.episode_status
            self.metadata["episode_error"] = self.episode_error
            status = self.episode_status or {}
            self.metadata["episode_recording_failed"] = bool(
                self.episode_error or status.get("error") or status.get("state") == "ERROR"
                or status.get("recording_failed_ever") or status.get("last_result") in ("failed", "incomplete"))
        self.stop_event.set()
        if self.thread is not None:
            self.thread.join(timeout=2)
            if self.thread.is_alive():
                self.camera_error = self.camera_error or "camera worker did not finish within 2 seconds"
        elif self.camera is not None:
            self.camera.release()
        if self.telemetry is not None:
            self.metadata["telemetry"] = self.telemetry.close()
        else:
            self.states.close()
            self.events.close()
        with self.io_lock:
            self.closed = True
            if self.index is not None:
                self.index.close()
            self.metadata.update(summary, ended_utc=datetime.now(timezone.utc).isoformat(), rows=self.row_count,
                                 frames=self.frame_count, camera_error=self.camera_error)
            if self.states_only_while_recording:
                self.metadata["state_recording_window"] = dict(
                    discarded_rows=self.discarded_state_rows,
                    first_state_timestamp_ns=self.first_state_timestamp_ns,
                    last_state_timestamp_ns=self.last_state_timestamp_ns)
            if self.metadata.get("episode_recording_failed"):
                self.metadata["recording_result"] = "failed_or_incomplete"
                if self.metadata.get("read_only_robot"):
                    self.metadata["result"] = "recording_fault"
            if self.camera_error:
                self.metadata["result"] = "recording_fault"
            if self.telemetry_error:
                self.metadata["result"] = "recording_fault"
                self.metadata["error"] = self.metadata.get("error") or self.telemetry_error
                self.metadata["recording_result"] = "failed_or_incomplete"
            self._save_metadata()
