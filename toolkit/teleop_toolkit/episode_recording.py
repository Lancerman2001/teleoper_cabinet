"""Opt-in RGB/depth episodes, with camera and disk work in a spawned process.

The parent only consumes fresh left-button edges and submits small telemetry
messages with ``put_nowait``. This module never imports robot or XR drivers.
Image/state association is a bounded PC-timestamp estimate, not hardware sync.
"""
from __future__ import annotations

from collections import deque
from datetime import datetime, timezone
import json
import math
import multiprocessing as mp
import os
from pathlib import Path
import queue
import signal
import time
import uuid

import numpy as np

from .camera_profiles import validate_camera_serials
from .timebase import CLOCK_DOMAIN, TIME_SCHEMA_VERSION

from .episode_keys import EpisodeKeys
from .xr_recording_stream import XRRecordingStream


MODES = ("rgbd", "rgb", "depth")
_STOP_REASONS = ("left_trigger_or_operator_stop", "xr_connection_lost", "xr_epoch_changed", "operator_stop")


def _plain(value):
    if isinstance(value, np.ndarray):
        return _plain(value.tolist())
    if isinstance(value, np.generic):
        return _plain(value.item())
    if isinstance(value, Path):
        return str(value)
    if isinstance(value, dict):
        return {str(k): _plain(v) for k, v in value.items()}
    if isinstance(value, (tuple, list)):
        return [_plain(v) for v in value]
    if isinstance(value, float) and not math.isfinite(value):
        return None
    if value is None or isinstance(value, (str, int, float, bool)):
        return value
    raise TypeError(f"Episode telemetry contains unsupported {type(value).__name__}")


def _joint(value):
    try:
        q = np.asarray(value, dtype=float).reshape(-1)
        return q if q.shape == (6,) and np.isfinite(q).all() else None
    except (TypeError, ValueError):
        return None


def _timestamp(value):
    return int(value) if isinstance(value, (int, np.integer)) and not isinstance(value, bool) and value > 0 else None


def _options(config):
    recording = config.get("recording", {})
    options = recording.get("episodes", config)
    if not isinstance(options, dict):
        raise ValueError("recording.episodes must be a mapping")
    options = dict(options)
    options.setdefault("camera", recording.get("realsense", {}))
    return options


def _real_camera(config, mode):
    # The optional SDK is not loaded in the arm/XR process.
    from .realsense_capture import RealSenseCapture
    return RealSenseCapture(config, mode)


def _stream_keys(mode, cameras=None):
    streams = ('rgb', 'depth') if mode == 'rgbd' else (mode,)
    if cameras:
        return tuple(f'{camera}/{stream}' for camera in cameras for stream in streams)
    return streams


def _frame_key(frame):
    camera = getattr(frame, 'camera_id', None)
    return f'{camera}/{frame.stream}' if camera is not None else frame.stream


def _image_folder(stream_key):
    camera, _, stream = stream_key.rpartition('/')
    return f'{stream}_{camera}' if camera else stream


class _CameraSet:
    """Open independent pipelines and poll each with a short timeout."""

    def __init__(self, factory, profile, cameras, mode):
        self.factory, self.profile, self.cameras, self.mode = factory, profile, cameras, mode
        self.opened = {}

    def start(self):
        metadata = {}
        for camera, serial in self.cameras.items():
            try:
                capture = self.factory(dict(self.profile, serial=serial), self.mode)
                self.opened[camera] = capture
                metadata[camera] = capture.start()
            except Exception as exc:
                raise RuntimeError(f'{camera} ({serial}): {exc}') from exc
        return metadata

    def read(self, timeout_ms):
        deadline = time.monotonic() + timeout_ms / 1000
        batches = []
        while not batches and time.monotonic() < deadline:
            for camera, capture in self.opened.items():
                try:
                    frames = capture.read(timeout_ms=1)
                except Exception as exc:
                    raise RuntimeError(f'{camera}: {exc}') from exc
                for frame in frames:
                    frame.camera_id = camera
                    batches.append(frame)
        return batches

    def close(self):
        opened, self.opened = self.opened, {}
        errors = []
        for camera, capture in opened.items():
            try:
                capture.close()
            except Exception as exc:
                errors.append(f'{camera}: {exc}')
        if errors:
            raise RuntimeError(', '.join(errors))


def _frame_image(frame, selected):
    key = _frame_key(frame)
    if key not in selected:
        raise ValueError(f"Camera returned unselected stream {key!r}")
    image = np.asarray(frame.image)
    if frame.stream == "depth" and (image.dtype != np.uint16 or image.ndim != 2):
        raise ValueError("Depth frames must retain the original 2D uint16 Z16 values")
    if frame.stream == "rgb" and (image.dtype != np.uint8 or image.ndim != 3 or image.shape[2] != 3):
        raise ValueError("RGB frames must be uint8 BGR8 images")
    return image


class _WarmupTracker:
    """Require a recent continuous run from every selected camera stream."""

    minimum_frames = 3
    freshness_ns = 200_000_000

    def __init__(self, selected, fps, *, minimum_duration_s=0):
        self.selected = tuple(selected)
        self.minimum_duration_ns = round(float(minimum_duration_s)*1e9)
        self.max_gap_ns = max(self.freshness_ns, int(3e9 / float(fps)))
        self.discarded = dict.fromkeys(self.selected, 0)
        self.last = {}

    def observe(self, frame):
        stream = _frame_key(frame)
        received = _timestamp(frame.pc_received_ns)
        number = int(frame.frame_number)
        metadata = frame.metadata or {}
        segment = metadata.get("timestamp_segment")
        generation = metadata.get("capture_generation")
        previous = self.last.get(stream)
        reasons = []
        if received is None:
            reasons.append("invalid_pc_received_time")
        if previous is not None:
            if number != previous["frame_number"] + 1:
                reasons.append("frame_number_discontinuity")
            if segment != previous["timestamp_segment"]:
                reasons.append("timestamp_segment_change")
            if generation != previous["capture_generation"]:
                reasons.append("capture_generation_change")
            prior_pc = previous["pc_received_ns"]
            if prior_pc is None or received is None or received <= prior_pc:
                reasons.append("nonincreasing_pc_received_time")
            elif received - prior_pc > self.max_gap_ns:
                reasons.append("pc_received_time_gap")
        count = (1 if received is not None else 0) if previous is None or reasons else previous["consecutive_frames"] + 1
        self.discarded[stream] += 1
        self.last[stream] = dict(frame_number=number, timestamp_segment=segment,
                                 capture_generation=generation, pc_received_ns=received,
                                 first_consecutive_pc_ns=(received if previous is None or reasons
                                                          else previous['first_consecutive_pc_ns']),
                                 consecutive_frames=count,
                                 reset_count=(previous["reset_count"] if previous else 0) + bool(reasons),
                                 last_reset_reasons=reasons or (previous["last_reset_reasons"] if previous else []))

    def ready(self, now_ns):
        return all(stream in self.last
                   and self.last[stream]["consecutive_frames"] >= self.minimum_frames
                   and self.last[stream]["pc_received_ns"] is not None
                   and self.last[stream]["first_consecutive_pc_ns"] is not None
                   and self.last[stream]["pc_received_ns"]-self.last[stream]["first_consecutive_pc_ns"] >= self.minimum_duration_ns
                   and 0 <= now_ns - self.last[stream]["pc_received_ns"] <= self.freshness_ns
                   for stream in self.selected)

    def metadata(self):
        return dict(warmup_frames_discarded=dict(self.discarded),
                    warmup_last_frames=_plain(self.last),
                    warmup_requirements=dict(minimum_consecutive_frames=self.minimum_frames,
                                             minimum_streaming_duration_s=self.minimum_duration_ns/1e9,
                                             max_receive_gap_ms=self.max_gap_ns / 1e6,
                                             latest_frame_max_age_ms=self.freshness_ns / 1e6))


class _EpisodeWriter:
    """Worker-owned incremental files; also testable without any camera SDK."""

    def __init__(self, path, mode, metadata, options, requested_ns):
        self.path = Path(path)
        self.mode = mode
        self.options = options
        self.cameras = options.get('cameras')
        self.selected = _stream_keys(mode, self.cameras)
        self.image_folders = {key: _image_folder(key) for key in self.selected}
        self.stream_counts = dict.fromkeys(self.selected, 0)
        self.path.mkdir(parents=True, exist_ok=False)
        self.files = {}
        self.pending = deque()
        self.history = deque(maxlen=int(options.get("state_cache_size", 512)))
        self.pending_limit = int(options.get("pending_frame_limit", 32))
        self.max_gap_ns = int(float(options.get("max_state_gap_ms", 100)) * 1e6)
        self.pair_gap_ns = int(float(options.get("pairing_max_gap_ms", 100)) * 1e6)
        self.pair_wait_ns = int(float(options.get("pairing_wait_ms", 100)) * 1e6)
        self.max_joint_delta_deg = float(options.get("max_joint_delta_deg", 30))
        self.previous_q = self.previous_t = self.first_q = self.previous_command = None
        self.last_frame_times = {}
        self.last_frame_numbers = {}
        self.started_ns = None
        self.invalid_reasons = set()
        self.counts = dict(states=0, frames=0, rgb=0, depth=0, dropped_states=0,
                           dropped_frames=0, invalid_states=0, unpaired_frames=0,
                           timing_discontinuities=0, frame_number_gap_events=0,
                           skipped_frame_numbers=0)
        self.metadata = dict(_plain(metadata), schema_version=2, mode=mode,
                             requested_start_ns=int(requested_ns), actual_start_ns=None,
                             started_utc=datetime.now(timezone.utc).isoformat(),
                             worker_pid=os.getpid(), state="STARTING", result="incomplete",
                             finished=False, hardware_synchronized=False,
                             time_basis="PC monotonic_ns; camera hardware clock mapping is estimated",
                             pairing="bounded buffered PC timestamp estimate; no physical calibration",
                             demonstration_valid_scope="file/sample completeness only; not physical synchronization or demonstration acceptance",
                             robot_control_side_effects=False)
        # An interrupted/killed worker leaves an explicitly incomplete manifest.
        self._manifest()
        try:
            for folder in self.image_folders.values():
                (self.path / folder).mkdir()
            for name in ("states", "frames", "events"):
                self.files[name] = (self.path / f"{name}.jsonl").open("w", encoding="utf-8")
            self.event("start_requested", requested_start_ns=requested_ns)
        except BaseException:
            for stream in self.files.values():
                stream.close()
            raise

    def _manifest(self):
        complete = self.metadata.get("finished") is True and self.metadata.get("result") == "completed" and not self.invalid_reasons
        self.metadata.update(counts=dict(self.counts), invalid_reasons=sorted(self.invalid_reasons),
                             demonstration_valid=bool(complete), data_complete=bool(complete))
        if self.cameras:
            self.metadata['camera_stream_counts'] = dict(self.stream_counts)
        temporary = self.path / "episode.json.tmp"
        with temporary.open("w", encoding="utf-8") as stream:
            json.dump(_plain(self.metadata), stream, ensure_ascii=False, indent=2, allow_nan=False)
            stream.write("\n")
            stream.flush()
        temporary.replace(self.path / "episode.json")

    def _line(self, name, row):
        stream = self.files[name]
        row = dict(row, episode_write_started_ns=time.monotonic_ns())
        stream.write(json.dumps(_plain(row), ensure_ascii=False, allow_nan=False) + "\n")
        stream.flush()

    def event(self, event, **fields):
        self._line("events", dict(event=event, pc_monotonic_ns=time.monotonic_ns(), **fields))

    def ready(self, camera_metadata, now_ns):
        self.started_ns = int(now_ns)
        self.metadata.update(actual_start_ns=self.started_ns, state="RECORDING")
        self.metadata['cameras' if self.cameras else 'camera'] = _plain(camera_metadata)
        self.event("camera_ready", actual_start_ns=self.started_ns, camera=camera_metadata)
        self._manifest()

    def mark_dropped_states(self, count):
        count = int(count)
        if count > self.counts["dropped_states"]:
            self.counts["dropped_states"] = count
            self.invalid_reasons.add("state_queue_saturated")
            self.event("state_queue_saturated", dropped_states=count)
            self._manifest()

    def add_state(self, row):
        row = _plain(row)
        stamp = _timestamp(row.get("state_timestamp_ns"))
        if self.started_ns is None or stamp is not None and stamp < self.started_ns:
            return False
        q = _joint(row.get("joint_deg", row.get("joint_deg6")))
        command = _joint(row.get("command_joint_deg"))
        index = self.counts["states"]
        row.update(state_index=index, measured_dq_deg=None, measured_dq_from_first_deg=None,
                   command_dq_deg=None, dt_s=None, observed_dt_s=None,
                   delta_valid=False, delta_baseline=True, delta_baseline_reason=None)
        valid_time = stamp is not None
        if q is None or not valid_time:
            row["delta_baseline_reason"] = "invalid_joint_feedback" if q is None else "invalid_state_timestamp"
            self.invalid_reasons.add(row["delta_baseline_reason"])
            self.counts["invalid_states"] += 1
            self.previous_q = self.previous_t = self.previous_command = None
            self.history.clear()
        else:
            row["joint_deg"] = q.tolist()
            if self.first_q is None:
                self.first_q = q.copy()
            row["measured_dq_from_first_deg"] = (q - self.first_q).tolist()
            dt = None if self.previous_t is None else stamp - self.previous_t
            row["observed_dt_s"] = None if dt is None else dt / 1e9
            row["dt_s"] = None if dt is None or dt <= 0 else dt / 1e9
            if self.previous_q is None:
                row["delta_baseline_reason"] = "first_or_recovered_sample"
            elif dt <= 0 or dt > self.max_gap_ns or np.max(np.abs(q - self.previous_q)) > self.max_joint_delta_deg:
                reason = ("nonincreasing_state_time" if dt <= 0 else
                          "state_time_gap" if dt > self.max_gap_ns else "joint_feedback_jump")
                row["delta_baseline_reason"] = reason
                self.invalid_reasons.add(reason)
                self.counts["timing_discontinuities"] += 1
                self.history.clear()
            else:
                row.update(measured_dq_deg=(q - self.previous_q).tolist(), delta_valid=True,
                           delta_baseline=False)
                if command is not None and self.previous_command is not None:
                    row["command_dq_deg"] = (command - self.previous_command).tolist()
            self.previous_q, self.previous_t = q.copy(), stamp
            self.previous_command = None if command is None else command.copy()
            self.history.append(dict(index=index, timestamp_ns=stamp, q=q.tolist()))
        self._line("states", row)
        self.counts["states"] += 1
        self.flush_pending()
        return True

    def _pair(self, stamp, *, final=False):
        if stamp is None:
            return {"status": "unpaired", "reason": "invalid_frame_timestamp"}
        history = list(self.history)
        left = next((s for s in reversed(history) if s["timestamp_ns"] <= stamp), None)
        right = next((s for s in history if s["timestamp_ns"] >= stamp), None)
        if left is not None and right is not None:
            dt = right["timestamp_ns"] - left["timestamp_ns"]
            if dt == 0:
                return dict(status="timestamp_match_estimated", state_indices=[left["index"]],
                            joint_deg_estimate=left["q"], offset_ms=0.0)
            if (dt <= self.max_gap_ns and stamp - left["timestamp_ns"] <= self.pair_gap_ns
                    and right["timestamp_ns"] - stamp <= self.pair_gap_ns):
                weight = (stamp - left["timestamp_ns"]) / dt
                q = (1 - weight) * np.asarray(left["q"]) + weight * np.asarray(right["q"])
                return dict(status="interpolated_PC_timestamp_estimate",
                            state_indices=[left["index"], right["index"]],
                            state_timestamps_ns=[left["timestamp_ns"], right["timestamp_ns"]],
                            right_weight=weight, joint_deg_estimate=q.tolist())
        if not final:
            return None
        nearest = min(history, key=lambda s: abs(s["timestamp_ns"] - stamp), default=None)
        if nearest is not None and abs(nearest["timestamp_ns"] - stamp) <= self.pair_gap_ns:
            return dict(status="nearest_estimated", state_indices=[nearest["index"]],
                        state_timestamps_ns=[nearest["timestamp_ns"]], joint_deg_estimate=nearest["q"],
                        offset_ms=(nearest["timestamp_ns"] - stamp) / 1e6)
        return {"status": "unpaired", "reason": "no_robot_state_within_window"}

    def add_frame(self, frame):
        import cv2

        stream = frame.stream
        key = _frame_key(frame)
        image = _frame_image(frame, self.selected)
        stamp = _timestamp(frame.timestamp_ns)
        if self.started_ns is None or stamp is not None and stamp < self.started_ns:
            self.counts["dropped_frames"] += 1
            self.event("pre_ready_frame_discarded", stream=key, timestamp_ns=stamp)
            return
        number = self.stream_counts[key]
        suffix = ".jpg" if stream == "rgb" else ".png"
        folder = self.image_folders[key]
        filename = f"{folder}/{number:08d}{suffix}"
        temporary = self.path / folder / f".pending-{number:08d}{suffix}"
        parameters = ([int(cv2.IMWRITE_JPEG_QUALITY), int(self.options.get("jpeg_quality", 95))]
                      if stream == "rgb" else [int(cv2.IMWRITE_PNG_COMPRESSION), 1])
        try:
            if not cv2.imwrite(str(temporary), image, parameters):
                raise OSError(f"Image encoding/write failed: {filename}")
            temporary.replace(self.path / filename)
        finally:
            temporary.unlink(missing_ok=True)
        now = time.monotonic_ns()
        raw_device_time = frame.device_timestamp_ms
        try:
            device_time = None if raw_device_time is None else float(raw_device_time)
            if device_time is not None and not math.isfinite(device_time):
                device_time = None
        except (TypeError, ValueError, OverflowError):
            device_time = None
        frame_number = int(frame.frame_number)
        previous_number = self.last_frame_numbers.get(key)
        gap = max(0, frame_number - previous_number - 1) if previous_number is not None else 0
        if gap:
            self.counts["frame_number_gap_events"] += 1
            self.counts["skipped_frame_numbers"] += gap
            self.event("camera_frame_number_gap", stream=key, previous_frame_number=previous_number,
                       frame_number=frame_number, skipped_frame_numbers=gap,
                       attribution="camera_or_transport_or_worker; not measured separately")
        self.last_frame_numbers[key] = frame_number
        row = dict(frame_index=self.counts["frames"], stream=stream, stream_index=number,
                   xr_connection_generation=self.metadata.get("xr_connection_generation"),
                   file=filename, frame_number=frame_number, timestamp_ns=stamp,
                   frame_number_gap=gap, frame_gap_attribution="camera_or_transport_or_worker_unspecified" if gap else None,
                   device_timestamp_ms=device_time,
                   timestamp_domain=str(frame.timestamp_domain), pc_received_ns=int(frame.pc_received_ns),
                   timestamp_source=str(frame.timestamp_source), metadata=_plain(frame.metadata),
                   shape=list(image.shape), dtype=str(image.dtype),
                   encoding="JPEG/BGR8" if stream == "rgb" else "PNG/uint16/raw_Z16",
                   hardware_synchronized=False)
        if self.cameras:
            row['camera_id'] = frame.camera_id
        mapping_valid = (frame.metadata or {}).get("timestamp_mapping_valid")
        row["time_schema_version"] = TIME_SCHEMA_VERSION
        row["frame_timing"] = dict(clock_domain=CLOCK_DOMAIN,
            source_timestamp_ms=device_time, source_clock_domain=str(frame.timestamp_domain),
            sample_timestamp_ns=stamp,
            available_timestamp_ns=int((frame.metadata or {}).get("pc_available_ns", frame.pc_received_ns)),
            timestamp_mapping_valid=mapping_valid, timestamp_event="sdk_frame",
            exposure_time_corrected=False, accuracy_bound_ns=None)
        previous = self.last_frame_times.get(key)
        row["timestamp_valid"] = stamp is not None and (previous is None or stamp > previous)
        if not row["timestamp_valid"]:
            self.invalid_reasons.add("nonincreasing_or_invalid_frame_time")
            row["pairing"] = {"status": "unpaired", "reason": "nonincreasing_or_invalid_frame_time"}
        if stamp is not None:
            self.last_frame_times[key] = stamp
        self.counts["frames"] += 1
        self.counts[stream] += 1
        self.stream_counts[key] += 1
        if len(self.pending) >= self.pending_limit:
            self._finish_frame(self.pending.popleft(), force=True)
        self.pending.append((row, now))
        self.flush_pending()

    def _finish_frame(self, pending, *, force=False):
        row, received = pending
        pairing = row.get("pairing") or self._pair(row["timestamp_ns"], final=force)
        if pairing is None:
            return False
        row["pairing"] = dict(pairing, finalized_pc_ns=time.monotonic_ns(),
                              method="bounded_received_state_buffer", hardware_synchronized=False)
        if pairing["status"] == "unpaired":
            self.counts["unpaired_frames"] += 1
            self.invalid_reasons.add("unpaired_frames")
        self._line("frames", row)
        return True

    def flush_pending(self, *, final=False):
        now = time.monotonic_ns()
        while self.pending:
            pending = self.pending[0]
            force = final or now - pending[1] >= self.pair_wait_ns
            if not self._finish_frame(pending, force=force):
                break
            self.pending.popleft()

    def finish(self, reason, *, error=None, cancelled=False):
        self.flush_pending(final=True)
        if cancelled:
            self.invalid_reasons.add("recording_interrupted")
        if not self.counts["states"]:
            self.invalid_reasons.add("no_robot_states")
        for stream in self.selected:
            if not self.stream_counts[stream]:
                self.invalid_reasons.add(f"no_{stream}_frames")
        if error:
            self.invalid_reasons.add("camera_or_disk_error")
        result = "failed" if error else "incomplete" if cancelled or self.invalid_reasons else "completed"
        self.event("episode_finished", reason=reason, result=result, error=error, counts=self.counts)
        for stream in self.files.values():
            stream.flush()
            os.fsync(stream.fileno())
        self.metadata.update(state="FINISHED", result=result, finished=True, error=error,
                             interrupted=bool(cancelled),
                             xr_disconnect_reason=reason if reason.startswith("xr_") else None,
                             end_reason=reason, ended_ns=time.monotonic_ns(),
                             ended_utc=datetime.now(timezone.utc).isoformat())
        self._manifest()
        for stream in self.files.values():
            stream.close()
        return dict(path=str(self.path), result=result, error=error, counts=dict(self.counts),
                    demonstration_valid=not bool(self.invalid_reasons))

    def abandon(self):
        # Failure while finishing must not overwrite the initial incomplete marker.
        for stream in self.files.values():
            try:
                stream.close()
            except Exception:
                pass


def _worker_main(options, root, metadata, commands, states, results, stop_token,
                 stop_timestamp, stop_reason, stop_interrupted, closing, dropped, submitted, camera_factory):
    signal.signal(signal.SIGINT, signal.SIG_IGN)
    writer = camera = None
    camera_metadata = warmup = None
    camera_mode = None
    token = 0
    drop_base = 0
    reason = "operator_stop"
    last_stream_ns = {}
    last_status_ns = 0
    consumed = 0
    camera_profile = options.get('camera', {})
    cameras = options.get('cameras')

    def stop_cause():
        code = int(stop_reason.value)
        return _STOP_REASONS[code] if 0 <= code < len(_STOP_REASONS) else _STOP_REASONS[0]

    def emit(event, *, critical=True, **fields):
        try:
            results.put_nowait(dict(event=event, token=token, pc_monotonic_ns=time.monotonic_ns(), **fields))
        except queue.Full:
            if critical:
                raise RuntimeError("Episode result queue saturated")

    def open_and_warm(mode, deadline, *, minimum_duration_s=0, recording_token=None):
        nonlocal camera, camera_metadata, camera_mode, warmup
        selected = _stream_keys(mode, cameras)
        if camera is None:
            camera = (_CameraSet(camera_factory, camera_profile, cameras, mode) if cameras
                      else camera_factory(camera_profile, mode))
            camera_metadata = camera.start()
            camera_mode = mode
            warmup = _WarmupTracker(selected, camera_profile.get('fps', 30),
                                    minimum_duration_s=minimum_duration_s)
        elif not set(selected).issubset(warmup.selected):
            raise RuntimeError('Requested recording streams were not prewarmed')
        while not warmup.ready(time.monotonic_ns()):
            if closing.value or recording_token is not None and stop_token.value == recording_token:
                return False
            if time.monotonic_ns() >= deadline:
                now = time.monotonic_ns()
                missing = [s for s in warmup.selected if s not in warmup.last
                    or warmup.last[s]['consecutive_frames'] < warmup.minimum_frames
                    or warmup.last[s]['pc_received_ns'] is None
                    or not 0 <= now-warmup.last[s]['pc_received_ns'] <= warmup.freshness_ns
                    or warmup.last[s]['first_consecutive_pc_ns'] is None
                    or warmup.last[s]['pc_received_ns']-warmup.last[s]['first_consecutive_pc_ns'] < warmup.minimum_duration_ns]
                raise TimeoutError('Selected camera stream(s) warmup timed out: '+', '.join(missing))
            for frame in camera.read(timeout_ms=20):
                _frame_image(frame, warmup.selected)
                warmup.observe(frame)
        return True

    def finish(end_reason, *, error=None, cancelled=False):
        nonlocal writer, camera, camera_metadata, camera_mode, warmup
        if writer is None:
            return
        summary = None
        try:
            writer.metadata["state"] = "SAVING"
            writer.metadata["requested_stop_ns"] = int(stop_timestamp.value) or time.monotonic_ns()
            writer._manifest()
            if camera is not None:
                try:
                    camera.close()
                except Exception as exc:
                    error = f"{error + '; ' if error else ''}camera close: {type(exc).__name__}: {exc}"
                finally:
                    camera = None
            writer.mark_dropped_states(int(dropped.value) - drop_base)
            summary = writer.finish(end_reason, error=error, cancelled=cancelled)
        except Exception as exc:
            error = f"{error + '; ' if error else ''}{type(exc).__name__}: {exc}"
            try:
                writer.invalid_reasons.add("camera_or_disk_error")
                writer.metadata.update(state="FINISHED", result="failed", finished=True,
                                       error=error, end_reason=end_reason, ended_ns=time.monotonic_ns())
                writer._manifest()
            except Exception:
                pass
            writer.abandon()
            summary = dict(path=str(writer.path), result="failed", error=error,
                           counts=dict(writer.counts), demonstration_valid=False)
        finally:
            writer = None
            if camera is not None:
                try:
                    camera.close()
                except Exception:
                    pass
                camera = None
            camera_metadata = warmup = camera_mode = None
        emit("finished", **summary)

    try:
        while True:
            # Control queue is independent of telemetry saturation. STOP also
            # uses a shared token and is observed before admitting more data.
            for _ in range(16):
                try:
                    command = commands.get_nowait()
                except queue.Empty:
                    break
                kind = command["kind"]
                if kind == "close":
                    reason = command.get("reason", "operator_stop")
                    closing.value = 1
                elif kind == "event" and writer is not None and command.get("token") == token:
                    writer.event("left_input", input=command["input"])
                elif kind == 'prewarm' and writer is None and not closing.value:
                    try:
                        deadline = command['requested_ns']+int(float(options.get('startup_timeout_s', 15))*1e9)
                        ready = open_and_warm('rgbd', deadline,
                                              minimum_duration_s=options.get('prewarm_s', 2.))
                        if ready:
                            emit('prewarmed', camera=camera_metadata, warmup=warmup.metadata())
                    except Exception as exc:
                        if camera is not None:
                            try:camera.close()
                            except Exception:pass
                        camera = camera_metadata = camera_mode = warmup = None
                        emit('prewarm_failed', error=f'{type(exc).__name__}: {exc}')
                elif kind == "start" and writer is None and not closing.value:
                    token, drop_base = command["token"], command["drop_base"]
                    try:
                        episode_metadata = dict(metadata, xr_connection_generation=command.get("xr_connection_generation"))
                        writer = _EpisodeWriter(command["path"], command["mode"], episode_metadata,
                                                options, command["requested_ns"])
                        # Prove the optional encoder dependency in the worker,
                        # before reporting image acquisition as ready.
                        import cv2  # noqa: F401
                        if stop_token.value == token:
                            finish(stop_cause(), cancelled=True)
                            continue
                        deadline = command["requested_ns"] + int(float(options.get("startup_timeout_s", 15)) * 1e9)
                        reused_camera = camera is not None
                        open_and_warm(command['mode'], deadline, recording_token=token)
                        writer.metadata.update(warmup.metadata(), camera_prewarmed=reused_camera,
                                               capture_mode=camera_mode)
                        if stop_token.value == token or closing.value:
                            finish(stop_cause() if stop_token.value == token else "cancelled_during_start", cancelled=True)
                            continue
                        actual_start = time.monotonic_ns()
                        writer.ready(camera_metadata, actual_start)
                        last_stream_ns = dict.fromkeys(writer.selected, actual_start)
                        emit("ready", actual_start_ns=actual_start, path=str(writer.path), counts=dict(writer.counts))
                    except Exception as exc:
                        if writer is not None:
                            finish("camera_start_failed", error=f"{type(exc).__name__}: {exc}")
                        else:
                            emit("finished", path=command["path"], result="failed",
                                 error=f"{type(exc).__name__}: {exc}", counts={}, demonstration_valid=False)
            if writer is not None and (stop_token.value == token or closing.value):
                # All successfully submitted rows precede STOP in parent time.
                # Drain only rows of this episode and before its stop boundary.
                boundary = int(stop_timestamp.value) or time.monotonic_ns()
                drain_deadline = time.monotonic() + .2
                while consumed < int(submitted.value) and time.monotonic() < drain_deadline:
                    try:
                        item = states.get(timeout=.01)
                    except queue.Empty:
                        continue
                    consumed += 1
                    if item["token"] == token and item["submitted_ns"] <= boundary:
                        writer.add_state(item["row"])
                if consumed < int(submitted.value):
                    writer.mark_dropped_states(int(dropped.value) - drop_base + int(submitted.value) - consumed)
                finish(stop_cause() if stop_token.value == token else reason,
                       cancelled=bool(stop_interrupted.value) if stop_token.value == token else False)
            if closing.value:
                break
            if writer is None:
                # Discard old-episode telemetry; it must never enter a new one.
                for _ in range(int(options.get("queue_size", 256))):
                    try:
                        states.get_nowait()
                        consumed += 1
                    except queue.Empty:
                        break
                if camera is not None:
                    try:
                        for frame in camera.read(timeout_ms=20):
                            _frame_image(frame, warmup.selected)
                            warmup.observe(frame)
                        now = time.monotonic_ns()
                        if any(now-row['pc_received_ns'] > float(options.get('camera_stall_timeout_s', 5))*1e9
                               for row in warmup.last.values()):
                            raise TimeoutError('Prewarmed camera stream stalled')
                    except Exception as exc:
                        try:camera.close()
                        except Exception:pass
                        camera = camera_metadata = camera_mode = warmup = None
                        emit('prewarm_failed', error=f'{type(exc).__name__}: {exc}')
                else:
                    time.sleep(.005)
                continue
            try:
                writer.mark_dropped_states(int(dropped.value) - drop_base)
                for _ in range(64):
                    if stop_token.value == token or closing.value:
                        break
                    try:
                        item = states.get_nowait()
                    except queue.Empty:
                        break
                    consumed += 1
                    if item["token"] == token:
                        writer.add_state(item["row"])
                if stop_token.value == token or closing.value:
                    continue
                for frame in camera.read(timeout_ms=20):
                    if stop_token.value == token or closing.value:
                        break
                    key = _frame_key(frame)
                    if key not in writer.selected:
                        continue
                    writer.add_frame(frame)
                    last_stream_ns[key] = time.monotonic_ns()
                writer.flush_pending()
                now = time.monotonic_ns()
                stalled = [stream for stream, stamp in last_stream_ns.items()
                           if now - stamp > float(options.get("camera_stall_timeout_s", 5)) * 1e9]
                if stalled:
                    raise TimeoutError(f"Selected camera stream(s) stalled: {', '.join(stalled)}")
                if now - last_status_ns > 250_000_000:
                    emit("progress", critical=False, counts=dict(writer.counts),
                         demonstration_valid=not bool(writer.invalid_reasons))
                    last_status_ns = now
            except Exception as exc:
                finish("camera_or_disk_failed", error=f"{type(exc).__name__}: {exc}")
    except BaseException as exc:
        if writer is not None:
            try:
                finish("worker_failed", error=f"{type(exc).__name__}: {exc}")
            except BaseException:
                writer.abandon() if writer is not None else None
    finally:
        if camera is not None:
            try:camera.close()
            except Exception:pass


class EpisodeRecorder:
    """Non-blocking recording admission facade; construct only when opted in.

    ``camera_factory`` is an optional module-level picklable factory for tests.
    Neither construction nor observation connects to a camera. Explicit prewarm
    opens streams without files; START alone creates the image episode.
    """

    def __init__(self, config, root, metadata, *, camera_factory=None, mp_context=None):
        self.options = _options(config)
        if 'cameras' in self.options:
            validate_camera_serials(self.options['cameras'])
        if type(self.options.get("stop_session_on_trigger", False)) is not bool:
            raise ValueError("stop_session_on_trigger must be boolean")
        if type(self.options.get('prewarm', False)) is not bool:
            raise ValueError('prewarm must be boolean')
        duration = self.options.get('prewarm_s', 2.)
        if (isinstance(duration, bool) or not isinstance(duration, (int, float))
                or not math.isfinite(duration) or not .1 <= duration <= 10):
            raise ValueError('prewarm_s must be .1..10 seconds')
        for name, default in (("queue_size", 256), ("state_cache_size", 512),
                              ("pending_frame_limit", 32), ("max_state_gap_ms", 100),
                              ("pairing_max_gap_ms", 100), ("pairing_wait_ms", 100),
                              ("max_joint_delta_deg", 30), ("startup_timeout_s", 15),
                              ("save_timeout_s", 5), ("camera_stall_timeout_s", 5)):
            raw = self.options.get(name, default)
            if isinstance(raw, bool) or not isinstance(raw, (float, int)) or not math.isfinite(raw) or raw <= 0:
                raise ValueError(f"Invalid episode option {name}")
        if not 1 <= int(self.options.get("jpeg_quality", 95)) <= 100:
            raise ValueError("Episode JPEG quality must be 1..100")
        mode = self.options.get("mode", "rgb")
        if mode not in MODES:
            raise ValueError("Episode mode must be rgbd/rgb/depth")
        self.root = Path(root).expanduser().absolute()
        self.keys = EpisodeKeys(timeout_ms=self.options.get("input_timeout_ms", 250),
                                press_threshold=self.options.get("press_threshold", .55),
                                release_threshold=self.options.get("release_threshold", .2))
        self.xr_stream = XRRecordingStream(timeout_ms=self.options.get("reconnect_timeout_ms", 1000))
        self._pending_mode_reset = None
        self._active_xr_generation = None
        self._status = dict(state="IDLE", mode=mode, default_mode=mode, error=None, path=None, counts={},
                            camera_state='OFF', camera_prewarm=None,
                            demonstration_valid=True, input_ready=False,
                            stop_session_on_trigger=self.options.get("stop_session_on_trigger", False),
                            session_stop_requested=False, session_stop_requested_ns=None,
                            recording_gesture="left_trigger_toggle", trigger_release_required=False,
                            episode_results=dict(completed=0, incomplete=0, failed=0),
                            recording_failed_ever=False, last_error=None,
                            xr_stream_online=False, xr_connection_generation=0,
                            pending_mode_reset=False, last_mode_reset_reason=None)
        self._finished_tokens = set()
        self._closed = False
        self._queues_closed = False
        self._token = 0
        self._changed_ns = time.monotonic_ns()
        self._prewarm_started_ns = None
        self._last_events = deque(maxlen=32)
        self.context = mp_context or mp.get_context("spawn")
        self.commands = self.context.Queue(maxsize=16)
        self.states = self.context.Queue(maxsize=int(self.options.get("queue_size", 256)))
        self.results = self.context.Queue(maxsize=64)
        self.stop_token = self.context.Value("q", 0, lock=False)
        self.stop_timestamp = self.context.Value("q", 0, lock=False)
        self.stop_reason = self.context.Value("i", 0, lock=False)
        self.stop_interrupted = self.context.Value("b", 0, lock=False)
        self.closing = self.context.Value("b", 0, lock=False)
        self.dropped = self.context.Value("q", 0, lock=False)
        self.submitted = self.context.Value("q", 0, lock=False)
        self.process = self.context.Process(target=_worker_main,
            args=(self.options, str(self.root), _plain(metadata), self.commands, self.states, self.results,
                  self.stop_token, self.stop_timestamp, self.stop_reason, self.stop_interrupted,
                  self.closing, self.dropped, self.submitted,
                  camera_factory or _real_camera),
            name="teleop-episode-recorder", daemon=True)
        self.process.start()

    @property
    def status(self):
        self.poll()
        return dict(self._status, counts=dict(self._status["counts"]),
                    episode_results=dict(self._status["episode_results"]))

    def _record_result(self, result, error=None):
        if self._token and self._token not in self._finished_tokens:
            self._finished_tokens.add(self._token)
            self._status["episode_results"][result] += 1
        if result != "completed":
            self._status["recording_failed_ever"] = True
        if error:
            self._status["last_error"] = error

    def _apply_pending_mode_reset(self, now_ns=None):
        if self._pending_mode_reset is None or self._status["state"] != "IDLE":
            return False
        reset = self._pending_mode_reset
        self._status.update(mode=self._status["default_mode"], pending_mode_reset=False,
                            last_mode_reset_reason=reset["reason"],
                            last_mode_reset_generation=reset["generation"])
        self._pending_mode_reset = None
        self.keys.disarm("xr_connection_mode_reset", now_ns=now_ns)
        return True

    def poll(self):
        if self._queues_closed:
            return []
        events = []
        for _ in range(64):
            try:
                event = self.results.get_nowait()
            except queue.Empty:
                break
            events.append(event)
            self._last_events.append(event)
            if event['event'] == 'prewarmed':
                self._status.update(camera_state='READY', camera_prewarm=event)
                continue
            if event['event'] == 'prewarm_failed':
                self._status.update(camera_state='ERROR', error=event.get('error'), state='ERROR')
                continue
            if event.get("token") != self._token:
                continue
            if event["event"] == "ready":
                if self._status["state"] == "STARTING":
                    self._status.update(state="RECORDING", camera_state='READY', actual_start_ns=event["actual_start_ns"],
                                        counts=event.get("counts", {}))
                    self._changed_ns = time.monotonic_ns()
            elif event["event"] == "finished":
                self._record_result(event["result"], event.get("error"))
                self._status.update(state="IDLE", camera_state='OFF', last_result=event["result"], error=event.get("error"),
                                    counts=event.get("counts", {}),
                                    demonstration_valid=event.get("demonstration_valid", False))
                self._changed_ns = time.monotonic_ns()
                self._apply_pending_mode_reset()
            elif event["event"] == "progress":
                self._status.update(counts=event["counts"], demonstration_valid=event["demonstration_valid"])
        if not self._closed:
            elapsed = (time.monotonic_ns() - self._changed_ns) / 1e9
            state = self._status["state"]
            if (self._status['camera_state'] == 'WARMING' and self._prewarm_started_ns is not None
                    and time.monotonic_ns()-self._prewarm_started_ns > (float(self.options.get('startup_timeout_s', 15))+.25)*1e9):
                self.process.terminate()
                self._status.update(camera_state='ERROR', error='camera_prewarm_timeout', state='ERROR')
            limit = float(self.options.get("startup_timeout_s", 15) + .25 if state == "STARTING"
                          else self.options.get("save_timeout_s", 5))
            if state in ("STARTING", "SAVING") and elapsed > limit:
                self.process.terminate()
                self._status.update(state="ERROR", error=f"episode_{state.lower()}_timeout",
                                    demonstration_valid=False, last_result="incomplete")
                self._record_result("incomplete", self._status["error"])
            elif not self.process.is_alive():
                self._status.update(state="ERROR", error=self._status.get("error") or "episode_worker_exited",
                                    demonstration_valid=False, last_result="incomplete")
                self._record_result("incomplete", self._status["error"])
        self._status["input_ready"] = self.keys.armed
        self._status["trigger_release_required"] = self.keys.previous["trigger"]
        return events

    def prewarm_camera(self):
        self.poll()
        if self._closed or self._status['state'] != 'IDLE':
            raise RuntimeError('Camera prewarm requires an idle recorder')
        if self._status['camera_state'] in ('WARMING', 'READY'):
            return True
        now = time.monotonic_ns()
        self.commands.put_nowait(dict(kind='prewarm', requested_ns=now))
        self._prewarm_started_ns = now
        self._status['camera_state'] = 'WARMING'
        return True

    def request_start(self, *, timestamp_ns=None):
        self.poll()
        if self._closed or self._status["session_stop_requested"] or self._status["state"] != "IDLE":
            return False
        if self.options.get('prewarm', False) and self._status['camera_state'] != 'READY':
            return False
        now = time.monotonic_ns() if timestamp_ns is None else int(timestamp_ns)
        self._token += 1
        self.stop_timestamp.value = 0
        self.stop_reason.value = 0
        self.stop_interrupted.value = 0
        self._active_xr_generation = self.xr_stream.generation if self.xr_stream.online else None
        stamp = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%S")
        path = str(self.root / f"episode-{stamp}-{uuid.uuid4().hex[:8]}")
        command = dict(kind="start", token=self._token, mode=self._status["mode"],
                       xr_connection_generation=self._active_xr_generation,
                       path=path, requested_ns=now, drop_base=int(self.dropped.value))
        try:
            self.commands.put_nowait(command)
        except queue.Full:
            self._status.update(state="ERROR", error="episode_control_queue_saturated", demonstration_valid=False)
            return False
        self._status.update(state="STARTING", path=path, error=None, requested_start_ns=now,
                            actual_start_ns=None, counts={}, demonstration_valid=True)
        self._changed_ns = time.monotonic_ns()
        return True

    def request_stop(self, *, timestamp_ns=None, reason="left_trigger_or_operator_stop", interrupted=False):
        self.poll()
        if self._status["state"] not in ("STARTING", "RECORDING"):
            return False
        if reason not in _STOP_REASONS:
            raise ValueError(f"Unsupported episode stop reason {reason!r}")
        # Publish the cause before the independently observed cancellation token.
        self.stop_reason.value = _STOP_REASONS.index(reason)
        self.stop_interrupted.value = bool(interrupted)
        self.stop_timestamp.value = time.monotonic_ns() if timestamp_ns is None else int(timestamp_ns)
        self.stop_token.value = self._token
        self._status["state"] = "SAVING"
        self._status["requested_stop_reason"] = reason
        self._changed_ns = time.monotonic_ns()
        return True

    def cycle_mode(self):
        self.poll()
        if self._closed or self._status["state"] != "IDLE":
            return False
        self._status["mode"] = MODES[(MODES.index(self._status["mode"]) + 1) % len(MODES)]
        return True

    def observe_controls(self, left_controls=None):
        """Observe recording buttons before dispatch, without submitting a state."""
        if self._closed:
            return
        self.poll()
        # Once session shutdown is latched, keep collecting telemetry without
        # treating the absence of further XR reads as a new disconnect/cutoff.
        if self._status["session_stop_requested"]:
            return
        now = time.monotonic_ns()
        lifecycle = self.xr_stream.update(left_controls, now_ns=now)
        boundary = False
        for event in lifecycle:
            boundary = True
            self._last_events.append(event)
            if event["kind"] == "disconnected":
                reason = "xr_epoch_changed" if event["reason"] == "timestamp_reset_confirmed" else "xr_connection_lost"
                self.request_stop(timestamp_ns=event["timestamp_ns"], reason=reason, interrupted=True)
                self.keys.disarm("xr_stream_disconnected", now_ns=now)
            elif event["kind"] == "connected":
                if (self._status["state"] in ("STARTING", "RECORDING")
                        and self._active_xr_generation != event["generation"]):
                    self.request_stop(timestamp_ns=event["timestamp_ns"], reason="xr_epoch_changed", interrupted=True)
                self._pending_mode_reset = dict(event)
                self._status["pending_mode_reset"] = True
                self.keys.disarm("xr_stream_connected", now_ns=now)
                self._apply_pending_mode_reset(now)
        self._status.update(xr_stream_online=self.xr_stream.online,
                            xr_connection_generation=self.xr_stream.generation)
        actions = self.keys.update(left_controls, self._status["state"], now_ns=now)
        for action in actions:
            self._last_events.append(action)
            if action["kind"] == "stop":
                if self.options.get("stop_session_on_trigger", False):
                    self._status.update(session_stop_requested=True,
                                        session_stop_requested_ns=action["timestamp_ns"])
                else:
                    self.request_stop(timestamp_ns=action["timestamp_ns"])
            elif action["kind"] == "start" and not boundary:
                self.request_start(timestamp_ns=action["timestamp_ns"])
            elif action["kind"] == "cycle_mode" and not boundary:
                self.cycle_mode()
            if self._status["state"] in ("STARTING", "RECORDING", "SAVING"):
                try:
                    self.commands.put_nowait(dict(kind="event", token=self._token, input=action))
                except queue.Full:
                    self.dropped.value += 1
                    self._status.update(demonstration_valid=False, error="episode_control_queue_saturated")
        if boundary:
            # The connect event cannot itself supply the release that authorizes
            # START/X. A later fresh all-released sample must rearm the gate.
            self.keys.disarm("xr_connection_mode_reset", now_ns=now)
        self._status["input_ready"] = self.keys.armed

    def observe(self, row, left_controls=None):
        """Submit one small state row without disk, camera, encoding or waits."""
        if self._closed:
            return
        self.observe_controls(left_controls)
        now = time.monotonic_ns()
        if row is None or self._status["state"] != "RECORDING":
            return
        stamp = _timestamp(row.get("state_timestamp_ns")) if isinstance(row, dict) else None
        if stamp is not None and stamp < self._status["actual_start_ns"]:
            return
        try:
            frozen = _plain(row)
            if not isinstance(frozen, dict):
                raise TypeError("Episode state row must be a mapping")
            frozen["xr_connection_generation"] = self._active_xr_generation
            self.states.put_nowait(dict(token=self._token, row=frozen, submitted_ns=now))
            self.submitted.value += 1
        except (queue.Full, TypeError, ValueError):
            self.dropped.value += 1
            self._status.update(error="episode_state_queue_saturated_or_invalid",
                                demonstration_valid=False)

    def close(self, reason="operator_stop"):
        if self._closed:
            return self.status
        self.poll()
        if self._status["state"] in ("STARTING", "RECORDING"):
            self.request_stop()
        try:
            self.commands.put_nowait(dict(kind="close", reason=str(reason)))
        except queue.Full:
            pass
        self.closing.value = 1
        self._closed = True
        timeout = max(0.0, float(self.options.get("close_timeout_s", 2)))
        self.process.join(timeout=timeout)
        if self.process.is_alive():
            self.process.terminate()
            self.process.join(timeout=.2)
            self._status.update(error="episode_worker_shutdown_timeout", last_result="incomplete",
                                demonstration_valid=False)
            self._record_result("incomplete", self._status["error"])
        self.poll()
        self._status["state"] = "CLOSED"
        for channel in (self.commands, self.states, self.results):
            channel.cancel_join_thread()
            channel.close()
        self._queues_closed = True
        return dict(self._status)
