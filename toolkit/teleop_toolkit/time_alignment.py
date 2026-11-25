"""Offline, traceable image/state alignment and causal training indices.

The input streams are never rewritten. Software interpolation and a declaration
in a calibration file do not establish hardware synchronization. This module
imports no hardware, XR, camera, or control code.
"""
from __future__ import annotations

from bisect import bisect_left, bisect_right
from collections import Counter, defaultdict
from dataclasses import dataclass
from datetime import datetime, timezone
import hashlib
import json
import math
from pathlib import Path
import uuid

from .camera_profiles import episode_camera
from .gripper_opening import closed_zero_offset, opening_from_feedback
from .timebase import CLOCK_DOMAIN, timestamp


def _number(value):
    return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value)


def _joint(value):
    if not isinstance(value, (list, tuple)) or len(value) != 6 or not all(_number(v) for v in value):
        return None
    return tuple(float(v) for v in value)


def _reject_constant(value):
    raise ValueError(f"Non-finite JSON value: {value}")


def _json(path):
    return json.loads(path.read_text(encoding="utf-8"), parse_constant=_reject_constant)


def _rows(path):
    with path.open(encoding="utf-8") as stream:
        for index, line in enumerate(stream):
            try:
                row = json.loads(line, parse_constant=_reject_constant)
            except ValueError as exc:
                raise ValueError(f"{path}:{index + 1}: {exc}") from exc
            if not isinstance(row, dict):
                raise ValueError(f"{path}:{index + 1}: expected an object")
            yield index, row


def _write_json(path, value):
    path.write_text(json.dumps(value, ensure_ascii=False, indent=2, allow_nan=False) + "\n", encoding="utf-8")


def _line(stream, value):
    stream.write(json.dumps(value, ensure_ascii=False, allow_nan=False) + "\n")


def _fingerprint(path):
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(block)
    return dict(path=str(path), size=path.stat().st_size, sha256=digest.hexdigest())


def _media_signature(path):
    if path is None:
        return None
    try:
        stat = path.stat()
    except OSError:
        return None
    if not path.is_file() or stat.st_size <= 0:
        return None
    return dict(size=stat.st_size, mtime_ns=stat.st_mtime_ns, inode=stat.st_ino)


def _stats(values):
    values = sorted(values)
    if not values:
        return dict(n=0)
    def percentile(p):
        pos = (len(values) - 1) * p
        lo, hi = math.floor(pos), math.ceil(pos)
        return values[lo] + (values[hi] - values[lo]) * (pos - lo)
    return dict(n=len(values), min=values[0], p50=percentile(.5), p95=percentile(.95),
                p99=percentile(.99), max=values[-1])


def _binding(manifest):
    camera = manifest.get("camera") or {}
    device = camera.get("device") or {}
    profiles = {name: {k: p.get(k) for k in ("width", "height", "fps", "format")}
                for name, p in camera.get("streams", {}).items()}
    robot = (manifest.get("config") or {}).get("robot") or {}
    control = (manifest.get("config") or {}).get("control") or {}
    return dict(camera_serial=device.get("serial"), camera_firmware=device.get("firmware"),
                camera_sdk_version=camera.get("sdk_version"),
                camera_mode=manifest.get("mode"), profiles=profiles,
                robot_model=robot.get("model"),
                robot_endpoint={k: robot.get(k) for k in ("ip", "port")},
                feedback_rate_hz=control.get("rate_hz"),
                warmup_clock_segments={name: {k: entry.get(k) for k in ("timestamp_segment", "capture_generation")}
                    for name, entry in (manifest.get("warmup_last_frames") or {}).items()},
                host_boot_id=(manifest.get("recording_clock") or {}).get("host_boot_id"))


def calibration_template(manifest):
    """A deliberately unverified template bound to the observed configuration."""
    streams = ("rgb", "depth") if manifest.get("mode") == "rgbd" else (manifest.get("mode", "rgb"),)
    return dict(schema_version=1, calibration_id=f"time-{uuid.uuid4().hex[:12]}",
                clock_domain=CLOCK_DOMAIN, time_event="sdk_frame", reference="joint_TCP_query_midpoint",
                offset_convention="corrected_camera_ns = mapped_camera_ns + offset_ns",
                physical_verified=False, method=None, evidence=None, valid_for=_binding(manifest),
                streams={name: dict(offset_ns=0, residual_p95_ms=None, residual_max_ms=None)
                         for name in streams})


class Calibration:
    def __init__(self, path, manifest, max_error_ms):
        self.data = _json(Path(path)) if path else None
        self.expected_segments = (manifest.get("warmup_last_frames") or {})
        self.common_reasons = []
        if self.data is None:
            self.common_reasons.append("physical_calibration_missing")
            return
        data = self.data
        if not isinstance(data, dict) or data.get("schema_version") != 1:
            raise ValueError("Unsupported time calibration schema")
        if not isinstance(data.get("streams"), dict):
            raise ValueError("Calibration streams must be an object")
        if data.get("clock_domain") != CLOCK_DOMAIN or data.get("time_event") != "sdk_frame":
            raise ValueError("Calibration must reference PC monotonic SDK-frame time")
        if data.get("reference") != "joint_TCP_query_midpoint":
            raise ValueError("Calibration must reference measured joint/TCP feedback")
        if data.get("offset_convention") != calibration_template(manifest)["offset_convention"]:
            raise ValueError("Calibration offset sign convention is missing or unsupported")
        if data.get("physical_verified") is not True:
            self.common_reasons.append("physical_calibration_unverified")
        if not all(isinstance(data.get(k), str) and data[k].strip()
                   for k in ("calibration_id", "method", "evidence")):
            self.common_reasons.append("calibration_evidence_missing")
        if data.get("valid_for") != _binding(manifest):
            self.common_reasons.append("calibration_configuration_mismatch")
        self.max_error_ms = max_error_ms
        for name, entry in data.get("streams", {}).items():
            value = entry.get("offset_ns") if isinstance(entry, dict) else None
            if not isinstance(value, int) or isinstance(value, bool):
                raise ValueError(f"Calibration {name}.offset_ns must be an integer")

    def stream(self, name):
        reasons = list(self.common_reasons)
        if self.data is None:
            return 0, False, reasons
        entry = self.data.get("streams", {}).get(name)
        if entry is None:
            return 0, False, reasons + ["stream_calibration_missing"]
        p95, maximum = entry.get("residual_p95_ms"), entry.get("residual_max_ms")
        if not (_number(p95) and _number(maximum) and 0 <= p95 <= maximum):
            reasons.append("calibration_residuals_missing_or_invalid")
        elif p95 > self.max_error_ms:
            reasons.append("calibration_error_exceeds_budget")
        return entry["offset_ns"], not reasons, reasons

    def segment_matches(self, name, metadata):
        expected = self.expected_segments.get(name) or {}
        return (metadata.get("timestamp_segment", 0) == expected.get("timestamp_segment", 0)
                and (expected.get("capture_generation") is None
                     or metadata.get("capture_generation") == expected["capture_generation"]))


@dataclass
class State:
    index: int
    sample: int
    available: int | None
    q: tuple
    generation: object
    segment: int
    reference_valid: bool


class StateHistory:
    def __init__(self, path, max_gap_ns):
        self.groups = []
        self.times = []
        self.grippers = []
        self.intervals_ms, self.query_intervals_ms = [], []
        self.counts = Counter()
        previous, segment = None, -1
        for index, row in _rows(path):
            self.counts["rows"] += 1
            timing = row.get("state_timing") or {}
            stamp = timestamp(timing.get("sample_timestamp_ns", row.get("state_timestamp_ns")))
            available = timestamp(timing.get("available_timestamp_ns", row.get("robot_read_finished_ns")))
            q = _joint(row.get("joint_deg"))
            generation = row.get("xr_connection_generation")
            query_interval = timing.get("query_interval_ns")
            if not _number(query_interval):
                a, b = timestamp(row.get("joint_query_started_ns")), timestamp(row.get("joint_query_finished_ns"))
                query_interval = b - a if a is not None and b is not None and b >= a else None
            if _number(query_interval) and query_interval >= 0:
                self.query_intervals_ms.append(query_interval / 1e6)
            gripper = row.get("gripper") or {}
            if not isinstance(gripper, dict):
                gripper = {}
            gt = row.get("gripper_timing") or {}
            gs = timestamp(gt.get("sample_timestamp_ns", gripper.get("sample_timestamp_ns",
                           gripper.get("sampled_at_monotonic_ns"))))
            ga = timestamp(gt.get("available_timestamp_ns", gripper.get("sampled_at_monotonic_ns")))
            opening = opening_from_feedback(gripper)
            if gs is not None and ga is not None and gs <= ga and opening is not None:
                raw = gripper.get("actpos")
                self.grippers.append(dict(sample=gs, available=ga, position=opening,
                                          actpos=raw if _number(raw) else None, mode=gripper.get("mode"),
                                          closed_zero_offset=closed_zero_offset(gripper),
                                          state_index=index, generation=generation))
            query_start = timestamp(row.get("joint_query_started_ns"))
            query_end = timestamp(row.get("joint_query_finished_ns"))
            if (stamp is None or q is None or available is not None and available < stamp
                    or available is not None and query_end is not None and available < query_end
                    or timing and timing.get("clock_domain") != CLOCK_DOMAIN):
                self.counts["invalid_states"] += 1
                previous = None
                continue
            reference_valid = (query_start is not None and query_end is not None and query_end >= query_start
                               and stamp == (query_start + query_end) // 2)
            current = State(index, stamp, available, q, generation, segment, reference_valid)
            boundary = previous is None
            if previous is not None:
                dt = stamp - previous.sample
                self.intervals_ms.append(dt / 1e6)
                boundary = (dt <= 0 or dt > max_gap_ns or generation != previous.generation
                            or max(abs(a - b) for a, b in zip(q, previous.q)) > 30
                            or row.get("delta_baseline_reason") in
                            ("nonincreasing_state_time", "state_time_gap", "joint_feedback_jump"))
            if boundary:
                segment += 1
                self.groups.append([])
                self.times.append([])
            current.segment = segment
            self.groups[-1].append(current)
            self.times[-1].append(stamp)
            previous = current
        self.grippers.sort(key=lambda r: (r["sample"], r["state_index"]))
        self.gripper_times = [g["sample"] for g in self.grippers]
        self.counts["segments"] = len(self.groups)

    def pair(self, stamp, generation):
        matches = []
        for group, times in zip(self.groups, self.times):
            if not times or not times[0] <= stamp <= times[-1]:
                continue
            pos = bisect_left(times, stamp)
            if times[pos] == stamp:
                left = right = group[pos]
            else:
                left, right = group[pos - 1], group[pos]
            if generation is not None and (left.generation != generation or right.generation != generation):
                continue
            weight = 0. if left is right else (stamp - left.sample) / (right.sample - left.sample)
            q = [a + weight * (b - a) for a, b in zip(left.q, right.q)]
            matches.append(dict(state_indices=[left.index] if left is right else [left.index, right.index],
                state_timestamps_ns=[left.sample] if left is right else [left.sample, right.sample],
                state_available_ns=[left.available] if left is right else [left.available, right.available],
                state_segment=left.segment, joint_deg=q, right_weight=weight,
                state_reference_verified=left.reference_valid and right.reference_valid,
                state_span_ms=(right.sample - left.sample) / 1e6,
                nearest_state_offset_ms=min(stamp - left.sample, right.sample - stamp) / 1e6))
        if len(matches) != 1:
            return None, "ambiguous_state_segment" if matches else "no_bracketing_state"
        return matches[0], None

    def gripper(self, sample, decision, generation, max_age_ns):
        pos = bisect_right(self.gripper_times, sample)
        for entry in reversed(self.grippers[max(0, pos - 1000):pos]):
            if sample - entry["sample"] > max_age_ns:
                break
            if entry["available"] <= decision and (generation is None or entry["generation"] == generation):
                return dict(position=entry["position"], sample_timestamp_ns=entry["sample"],
                            actpos=entry["actpos"], mode=entry["mode"],
                            closed_zero_offset=entry["closed_zero_offset"],
                            available_timestamp_ns=entry["available"], state_index=entry["state_index"],
                            age_ms=(sample - entry["sample"]) / 1e6)
        return None


def _image_path(episode, relative):
    if not isinstance(relative, str) or not relative:
        return None
    target = (episode / relative).resolve()
    return target if target.is_relative_to(episode) else None


def _aligned_frames(episode, states, calibration, camera_id=None, *, rows=None):
    previous = {}
    for index, frame in (_rows(episode / "frames.jsonl") if rows is None else rows):
        if frame.get('camera_id') != camera_id:
            continue
        timing, metadata = frame.get("frame_timing") or {}, frame.get("metadata") or {}
        stream = frame.get("stream")
        sample = timestamp(timing.get("sample_timestamp_ns", frame.get("timestamp_ns")))
        available = timestamp(timing.get("available_timestamp_ns", metadata.get("pc_available_ns", frame.get("pc_received_ns"))))
        mapping = timing.get("timestamp_mapping_valid", metadata.get("timestamp_mapping_valid"))
        if mapping is None:
            mapping = frame.get("timestamp_source") in ("sdk_global_time_to_pc_monotonic", "sdk_system_time_to_pc_monotonic")
        if frame.get("timestamp_source") not in ("sdk_global_time_to_pc_monotonic", "sdk_system_time_to_pc_monotonic"):
            mapping = False
        if timing and (timing.get("clock_domain") != CLOCK_DOMAIN or timing.get("timestamp_event") != "sdk_frame"):
            mapping = False
        segment = [metadata.get("capture_generation"), metadata.get("timestamp_segment"),
                   metadata.get("clock_epoch"), frame.get("xr_connection_generation")]
        offset, verified, calibration_reasons = calibration.stream(stream)
        if mapping is not True:
            verified = False
            calibration_reasons.append("camera_clock_mapping_unverified_or_fallback")
        if not calibration.segment_matches(stream, metadata):
            verified = False
            calibration_reasons.append("camera_clock_segment_requires_revalidation")
        corrected = None if sample is None else sample + offset
        reasons = []
        if stream not in ("rgb", "depth"):
            reasons.append("unsupported_stream")
        if corrected is None or corrected <= 0:
            reasons.append("invalid_frame_time")
        if mapping is not True:
            reasons.append("camera_clock_mapping_unverified_or_fallback")
        if available is None or corrected is not None and corrected > available:
            reasons.append("frame_availability_unknown_or_before_measurement")
        prev = previous.get(stream)
        if prev and prev[0] == segment and sample is not None and sample <= prev[1]:
            reasons.append("nonincreasing_frame_time")
        previous[stream] = (segment, sample or 0)
        path = _image_path(episode, frame.get("file"))
        media_signature = _media_signature(path)
        if media_signature is None:
            reasons.append("image_file_missing_or_outside_episode")
        pair, pair_reason = states.pair(corrected, frame.get("xr_connection_generation")) if corrected is not None and corrected > 0 else (None, None)
        if pair_reason:
            reasons.append(pair_reason)
        if pair is not None and not pair["state_reference_verified"]:
            verified = False
            calibration_reasons.append("state_timestamp_reference_unverified")
        pair_available = None
        if pair is not None and available is not None and all(v is not None for v in pair["state_available_ns"]):
            pair_available = max(available, *pair["state_available_ns"])
        if pair_available is None:
            reasons.append("observation_availability_unknown")
        row = dict(alignment_index=index, frame_index=frame.get("frame_index", index), stream=stream,
            camera_id=camera_id, frame_number=frame.get("frame_number"), frame_number_gap=frame.get("frame_number_gap"),
            file=frame.get("file"), raw_frame_timestamp_ns=sample, sample_timestamp_ns=corrected,
            exposure_center_metadata_available="sensor_timestamp_us" in (metadata.get("raw_frame_metadata") or {}),
            timestamp_event="sdk_frame", exposure_time_corrected=False,
            frame_available_timestamp_ns=available, available_timestamp_ns=pair_available,
            clock_segment=segment, xr_connection_generation=frame.get("xr_connection_generation"),
            calibration_offset_ns=offset, physical_time_verified=verified,
            calibration_reasons=calibration_reasons, hardware_synchronized=False,
            media_signature=media_signature,
            alignment_valid=not reasons, invalid_reasons=reasons)
        if pair is not None:
            row.update(pair)
        yield row


class Commands:
    """SDK acknowledgements are command labels, never execution-time evidence."""
    def __init__(self, path):
        self.arms, self.grippers, self.stops = [], [], []
        self.return_home_ranges = {}
        if path is not None:
            for index, row in _rows(path):
                event = row.get("event")
                start = timestamp(row.get("command_started_ns", row.get("started_ns", row.get("pc_monotonic_ns"))))
                end = timestamp(row.get("command_finished_ns", row.get("finished_ns")))
                if start is None:
                    continue
                if event == "return_home_started":
                    self.return_home_ranges[start] = None
                    self.stops.append(start)
                elif event == "return_home_finished":
                    started = timestamp(row.get("started_ns"))
                    finished = timestamp(row.get("pc_monotonic_ns"))
                    if started in self.return_home_ranges and finished is not None and finished >= started:
                        self.return_home_ranges[started] = finished
                        self.stops.append(finished)
                elif event in ("stop_requested", "stop_report", "stop_sdk_returned", "fault", "grip_release_observed"):
                    self.stops.append(start)
                elif event == "arm_command":
                    self.arms.append(dict(source_event_index=index, command_id=row.get("command_id"),
                        started_ns=start, finished_ns=end, joint_deg=_joint(row.get("joint_deg")),
                        success=row.get("sdk_acknowledged") is True and row.get("backend") == "joint" and end is not None and end >= start))
                elif event == "gripper_command" or event == "gripper_completed":
                    success = row.get("sdk_acknowledged") is True if event == "gripper_command" else row.get("sdk_return_code") == 0
                    self.grippers.append(dict(source_event_index=index, started_ns=start, finished_ns=end,
                        position=row.get("position"), success=success and _number(row.get("position")) and end is not None and end >= start,
                        precise_send_time=event == "gripper_command" or timestamp(row.get("command_started_ns")) is not None))
                elif event in ("gripper_fault", "gripper_shutdown_timeout"):
                    self.grippers.append(dict(source_event_index=index, started_ns=start, success=False))
        self.arms.sort(key=lambda r: r["started_ns"])
        self.grippers.sort(key=lambda r: r["started_ns"])
        self.stops.sort()
        self.arm_times = [r["started_ns"] for r in self.arms]
        self.gripper_times = [r["started_ns"] for r in self.grippers]

    def arm_action(self, decision, end):
        """Select a confirmed six-axis target independently of the gripper."""
        stop_pos = bisect_left(self.stops, decision)
        if stop_pos < len(self.stops) and self.stops[stop_pos] < end:
            return None, ["stop_or_fault_in_action_interval"]
        begin, finish = bisect_left(self.arm_times, decision), bisect_left(self.arm_times, end)
        if any(not r["success"] or r["joint_deg"] is None for r in self.arms[begin:finish]):
            return None, ["unacknowledged_arm_command"]
        if begin < finish:
            arm, source = self.arms[begin], "first_command_in_interval"
        elif begin:
            arm, source = self.arms[begin - 1], "latched_target"
            if not arm["success"] or arm["joint_deg"] is None or arm["finished_ns"] > decision:
                return None, ["arm_target_unknown"]
            if stop_pos and self.stops[stop_pos - 1] >= arm["started_ns"]:
                return None, ["arm_target_invalidated_by_stop"]
        else:
            return None, ["acknowledged_arm_target_missing"]
        return dict(joint_deg=list(arm["joint_deg"]), arm_command=arm, source=source,
                    physical_execution_timestamp_ns=None), []

    def action(self, decision, end):
        action, reasons = self.arm_action(decision, end)
        if action is None:
            return None, reasons
        grip_pos = bisect_left(self.gripper_times, end)
        grip = self.grippers[grip_pos - 1] if grip_pos else None
        if grip is None or not grip["success"]:
            return None, ["acknowledged_gripper_target_missing"]
        reasons = [] if grip["precise_send_time"] else ["gripper_send_time_legacy_estimate"]
        return dict(action, gripper_target=grip["position"], gripper_command=grip), reasons

    def overlaps_return_home(self, start, end):
        return any(begin < end and (finish is None or finish >= start)
                   for begin, finish in self.return_home_ranges.items())


def _training_rows(aligned, states, commands, manifest, fps, max_age_ns, max_gripper_age_ns, *, stream="rgb"):
    observations = [r for r in aligned if r["stream"] == stream and r["frame_available_timestamp_ns"] is not None]
    observations.sort(key=lambda r: (r["frame_available_timestamp_ns"], r["alignment_index"]))
    if not observations:
        return
    ready = sorted((r for r in observations if r["alignment_valid"]),
                   key=lambda r: (r["available_timestamp_ns"], r["alignment_index"]))
    first = ready[0]["available_timestamp_ns"] if ready else observations[0]["frame_available_timestamp_ns"]
    last = max(r["frame_available_timestamp_ns"] for r in observations)
    origin = timestamp(manifest.get("actual_start_ns")) or first
    recording_end = timestamp(manifest.get("requested_stop_ns", manifest.get("ended_ns")))
    start_index = max(0, (max(0, first - origin) * fps + 999_999_999) // 1_000_000_000)
    end_index = max(start_index, (max(0, last - origin) * fps) // 1_000_000_000)
    raw_pos = ready_pos = 0
    latest = selected = None
    # Select the newest complete observation in the current camera clock segment.
    complete = {}
    for grid_index in range(start_index, end_index + 1):
        decision = origin + (grid_index * 1_000_000_000 + fps // 2) // fps
        end = origin + ((grid_index + 1) * 1_000_000_000 + fps // 2) // fps
        while raw_pos < len(observations) and observations[raw_pos]["frame_available_timestamp_ns"] <= decision:
            latest = observations[raw_pos]
            raw_pos += 1
        while ready_pos < len(ready) and ready[ready_pos]["available_timestamp_ns"] <= decision:
            item = ready[ready_pos]
            key = tuple(item["clock_segment"])
            old = complete.get(key)
            if old is None or item["sample_timestamp_ns"] > old["sample_timestamp_ns"]:
                complete[key] = item
            ready_pos += 1
        selected = None if latest is None else complete.get(tuple(latest["clock_segment"]))
        reasons = []
        if selected is None:
            reasons.append(f"no_causally_available_aligned_{stream}")
        elif not 0 <= decision - selected["sample_timestamp_ns"] <= max_age_ns:
            reasons.append("observation_too_old_or_from_future")
        if latest is not None and not latest["alignment_valid"]:
            reasons.append(f"latest_{stream}_unalignable")
        if selected is not None and latest is not None and latest.get("state_segment") != selected.get("state_segment"):
            reasons.append("state_segment_transition")
        if selected is not None:
            reasons.extend(selected["calibration_reasons"])
        if manifest.get("data_complete") is not True or manifest.get("result") != "completed":
            reasons.append("episode_not_complete")
        if recording_end is not None and end > recording_end:
            reasons.append("action_interval_outside_episode")
        grip = None if selected is None else states.gripper(selected["sample_timestamp_ns"], decision,
            selected["xr_connection_generation"], max_gripper_age_ns)
        if grip is None:
            reasons.append("gripper_feedback_missing_or_stale")
        action, action_reasons = commands.action(decision, end)
        reasons.extend(action_reasons)
        observation_start = decision if selected is None else selected.get(
            "observation_earliest_ns", selected["sample_timestamp_ns"])
        if commands.overlaps_return_home(observation_start, end):
            action = None
            reasons.append("automatic_return_home")
        row = dict(step_index=grid_index, fps=fps, decision_timestamp_ns=decision,
            interval_end_ns=end, timestamp_s=(decision - origin) / 1e9,
            alignment_index=None if selected is None else selected["alignment_index"],
            image_file=None if selected is None else selected["file"],
            observation_timestamp_ns=None if selected is None else selected["sample_timestamp_ns"],
            observation_available_ns=None if selected is None else selected["available_timestamp_ns"],
            image_age_ms=None if selected is None else (decision - selected["sample_timestamp_ns"]) / 1e6,
            joint_deg=None if selected is None else selected["joint_deg"], gripper_feedback=grip,
            action=action, training_valid=not reasons, invalid_reasons=sorted(set(reasons)))
        if selected is not None and "views" in selected:
            row.update(views=selected["views"], camera_span_ms=selected["camera_span_ms"])
        yield row


def _camera_manifest(manifest, camera_id):
    if camera_id is None:
        return manifest
    prefix = f'{camera_id}/'
    warmup = {key[len(prefix):]: value for key, value in (manifest.get('warmup_last_frames') or {}).items()
              if key.startswith(prefix)}
    return dict(manifest, camera=manifest['cameras'][camera_id], warmup_last_frames=warmup)


def _multiview_rows(frames, reference, streams, max_span_ms, commands):
    keys = [(camera, stream) for camera in sorted(frames) for stream in streams]
    reference_key = (reference, streams[0])
    series = defaultdict(list)
    for camera, stream in keys:
        for frame in frames[camera]:
            if (frame["stream"] == stream and (frame["sample_timestamp_ns"] or 0) > 0
                    and frame["media_signature"] is not None
                    and "camera_clock_mapping_unverified_or_fallback" not in frame["invalid_reasons"]
                    and "nonincreasing_frame_time" not in frame["invalid_reasons"]):
                series[camera, stream, frame["xr_connection_generation"]].append(frame)
    times = {}
    for key, rows in series.items():
        rows.sort(key=lambda row: row["sample_timestamp_ns"])
        times[key] = [row["sample_timestamp_ns"] for row in rows]
    max_span_ns = round(max_span_ms * 1e6)
    for anchor in frames[reference]:
        if anchor["stream"] != streams[0]:
            continue
        stamp = anchor["sample_timestamp_ns"]
        generation = anchor["xr_connection_generation"]
        views, chosen = {}, []
        reasons = set()
        for camera, stream in keys:
            frame = None
            key = (camera, stream, generation)
            if (camera, stream) == reference_key:
                frame = anchor
            elif stamp is not None and key in times:
                pos = bisect_left(times[key], stamp)
                frame = min(series[key][max(0, pos-1):pos+1],
                            key=lambda row: abs(row["sample_timestamp_ns"]-stamp))
            if frame is None:
                reasons.add("missing_view")
                views[f"{camera}/{stream}"] = None
                continue
            chosen.append(frame)
            delta = None if stamp is None else (frame["sample_timestamp_ns"]-stamp) / 1e6
            views[f"{camera}/{stream}"] = dict(file=frame["file"], frame_number=frame["frame_number"],
                alignment_index=frame["alignment_index"], sample_timestamp_ns=frame["sample_timestamp_ns"],
                raw_frame_timestamp_ns=frame["raw_frame_timestamp_ns"], delta_ms=delta,
                available_timestamp_ns=frame["frame_available_timestamp_ns"],
                clock_segment=frame["clock_segment"], joint_deg=frame.get("joint_deg"),
                alignment_valid=frame["alignment_valid"], physical_time_verified=frame["physical_time_verified"])
        timestamps = [row["sample_timestamp_ns"] for row in chosen if row["sample_timestamp_ns"] is not None]
        span = max(timestamps)-min(timestamps) if timestamps else None
        if span is not None and span > max_span_ns:
            reasons.add("camera_group_span_exceeded")
        if any(not row["alignment_valid"] for row in chosen):
            reasons.add("view_unaligned")
        if len({row.get("state_segment") for row in chosen}) > 1:
            reasons.add("view_state_segment_mismatch")
        available = [row["available_timestamp_ns"] for row in chosen]
        group_ready = max(available) if available and all(t is not None for t in available) else None
        if timestamps and commands.overlaps_return_home(min(timestamps), max(timestamps)+1):
            reasons.add("automatic_return_home")
        calibration_reasons = sorted({reason for row in chosen for reason in row["calibration_reasons"]})
        rgb_depth_delta_ms = {}
        if streams == ("rgb", "depth"):
            for camera in frames:
                rgb, depth = views[f"{camera}/rgb"], views[f"{camera}/depth"]
                if rgb and depth and rgb["sample_timestamp_ns"] and depth["sample_timestamp_ns"]:
                    rgb_depth_delta_ms[camera] = (depth["sample_timestamp_ns"]-rgb["sample_timestamp_ns"])/1e6
        yield dict(anchor, reference_camera=reference, views=views, calibration_reasons=calibration_reasons,
            rgb_depth_delta_ms=rgb_depth_delta_ms,
            observation_earliest_ns=min(timestamps) if timestamps else None,
            camera_span_ms=None if span is None else span / 1e6,
            available_timestamp_ns=group_ready, alignment_valid=not reasons and group_ready is not None,
            invalid_reasons=sorted(reasons))


def _stream_quality(selected):
    intervals = [(b["raw_frame_timestamp_ns"]-a["raw_frame_timestamp_ns"]) / 1e6
                 for a, b in zip(selected, selected[1:])
                 if a["raw_frame_timestamp_ns"] is not None and b["raw_frame_timestamp_ns"] is not None
                 and a["clock_segment"] == b["clock_segment"]]
    delivery = [(r["frame_available_timestamp_ns"]-r["raw_frame_timestamp_ns"]) / 1e6
                for r in selected if r["frame_available_timestamp_ns"] is not None
                and r["raw_frame_timestamp_ns"] is not None]
    positive = [interval for interval in intervals if interval > 0]
    return dict(frames=len(selected), aligned=sum(r["alignment_valid"] for r in selected),
                exposure_center_metadata_frames=sum(r["exposure_center_metadata_available"] for r in selected),
                intervals_ms=_stats(intervals), estimated_delivery_ms=_stats(delivery),
                measured_fps=len(positive)*1000/sum(positive) if positive else None,
                frame_number_gaps=sum(r["frame_number_gap"] or 0 for r in selected))


def _multiview_quality(groups):
    count = len(groups)
    complete = [row for row in groups if all(row["views"].values()) and row["camera_span_ms"] is not None]
    deltas = defaultdict(list)
    frame_ids = defaultdict(list)
    rgb_depth = defaultdict(list)
    for row in groups:
        for camera, delta in row["rgb_depth_delta_ms"].items():
            rgb_depth[camera].append(delta)
        for key, view in row["views"].items():
            values = deltas[key]
            if view is not None and view["delta_ms"] is not None:
                values.append(view["delta_ms"])
                frame_ids[key].append(view["alignment_index"])
    within_span = sum("camera_group_span_exceeded" not in row["invalid_reasons"] for row in complete)
    return dict(reference_frames=count, complete_groups=len(complete), groups_within_span=within_span,
        aligned_groups=sum(row["alignment_valid"] for row in groups),
        coverage=len(complete)/count if count else None,
        coverage_within_span=within_span/count if count else None,
        group_span_ms=_stats(row["camera_span_ms"] for row in complete),
        rgb_depth_delta_ms={camera: _stats(values) for camera, values in sorted(rgb_depth.items())},
        invalid_reasons=dict(Counter(reason for row in groups for reason in row["invalid_reasons"])),
        streams={key: dict(paired_groups=len(values), coverage=len(values)/count,
                           reused_frames=len(values)-len(set(frame_ids[key])),
                           signed_delta_ms=_stats(values), absolute_delta_ms=_stats(map(abs, values)))
                 for key, values in sorted(deltas.items())})


def align_episode(episode, *, output=None, fps=30, max_state_gap_ms=50., max_image_age_ms=100.,
                  max_gripper_age_ms=200., calibration=None, max_calibration_error_ms=20., camera=None,
                  multiview=False, max_camera_span_ms=18., camera_calibrations=None):
    """Create a new output directory. No training-valid claim without calibration."""
    if type(fps) is not int or not 1 <= fps <= 240:
        raise ValueError("fps must be an integer from 1 to 240")
    for value in (max_state_gap_ms, max_image_age_ms, max_gripper_age_ms, max_calibration_error_ms,
                  max_camera_span_ms):
        if not _number(value) or value <= 0:
            raise ValueError("Time alignment thresholds must be finite and positive")
    episode = Path(episode).expanduser().resolve()
    manifest = _json(episode / "episode.json")
    if not isinstance(manifest, dict):
        raise ValueError("episode.json must be an object")
    if manifest.get("finished") is not True:
        raise ValueError("Finish recording before offline alignment")
    camera_id = episode_camera(manifest, camera)
    if multiview and camera_id is None:
        raise ValueError("Multi-view alignment requires an episode with named cameras")
    cameras = sorted(manifest['cameras']) if multiview else [camera_id]
    camera_calibrations = dict(camera_calibrations or {})
    if camera_calibrations and not multiview:
        raise ValueError("Per-camera calibration requires multi-view mode")
    if set(camera_calibrations) - set(cameras):
        raise ValueError("Calibration supplied for an unrecorded camera")
    if calibration:
        if camera_id in camera_calibrations:
            raise ValueError("Duplicate calibration for the reference camera")
        camera_calibrations[camera_id] = calibration
    manifests = {view: _camera_manifest(manifest, view) for view in cameras}
    manifest = manifests[camera_id]
    domain = (manifest.get("recording_clock") or {}).get("domain")
    if domain is not None and domain != CLOCK_DOMAIN:
        raise ValueError("Episode clock is not PC monotonic time")
    events = episode / "events.jsonl"
    parent_session = episode.parent.parent
    if episode.parent.name == "episodes" and (parent_session / "session.json").is_file():
        events = parent_session / "events.jsonl"
    sources = [episode / "episode.json", episode / "states.jsonl", episode / "frames.jsonl"]
    if events.is_file():
        sources.append(events)
    sources.extend(sorted({Path(path).expanduser().resolve() for path in camera_calibrations.values()}))
    before = [_fingerprint(p) for p in sources]
    clocks = {view: Calibration(Path(camera_calibrations[view]).expanduser() if view in camera_calibrations else None,
                               manifests[view], max_calibration_error_ms) for view in cameras}
    states = StateHistory(episode / "states.jsonl", round(max_state_gap_ms * 1e6))
    source_rows = defaultdict(list)
    if multiview:
        for entry in _rows(episode / "frames.jsonl"):
            source_rows[entry[1].get("camera_id")].append(entry)
    frames_by_camera = {view: list(_aligned_frames(episode, states, clocks[view], view,
                        rows=source_rows[view] if multiview else None)) for view in cameras}
    frames = sorted((row for rows in frames_by_camera.values() for row in rows),
                    key=lambda row: row["alignment_index"])
    commands = Commands(events if events.is_file() else None)
    streams = ("rgb", "depth") if manifest.get("mode") == "rgbd" else (manifest.get("mode", "rgb"),)
    groups = (list(_multiview_rows(frames_by_camera, camera_id, streams, max_camera_span_ms, commands))
              if multiview else None)
    target = Path(output).expanduser().resolve() if output else episode / (
        "alignment-" + ("multiview-" if multiview else '') + (f'{camera_id}-' if camera_id else '')
        + datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%S") + "-" + uuid.uuid4().hex[:8])
    target.mkdir(parents=True, exist_ok=False)
    report = dict(schema_version=1, result="incomplete", episode=str(episode), output=str(target),
        clock_domain=CLOCK_DOMAIN, hardware_synchronized=False, source_files=before,
        calibration=clocks[camera_id].data,
        calibration_verification="declaration and configuration checked; no physical measurement performed by this command",
        parameters=dict(fps=fps, max_state_gap_ms=max_state_gap_ms, max_image_age_ms=max_image_age_ms,
                        max_gripper_age_ms=max_gripper_age_ms, max_calibration_error_ms=max_calibration_error_ms),
        action_semantics="first SDK-acknowledged joint target per interval; otherwise last acknowledged target unless stopped; gripper absolute target",
        training_ready_scope="time/sample availability and command labels only; task success, image decoding, and model preprocessing are not certified",
        units=dict(joint="deg", gripper="controller actpos/position units", time="ns"),
        includes_task_success_validation=False, includes_ACT_or_pi0_tensor_export=False)
    if camera_id is not None:
        report['camera_id'] = camera_id
    if multiview:
        report.update(multiview=True, reference_camera=camera_id,
                      camera_calibrations={view: clocks[view].data for view in cameras})
        report["parameters"]["max_camera_span_ms"] = max_camera_span_ms
    _write_json(target / "time_quality.json", report)
    try:
        for view in cameras:
            name = f"calibration_template-{view}.json" if multiview else "calibration_template.json"
            _write_json(target / name, calibration_template(manifests[view]))
        with (target / "alignment.jsonl").open("x", encoding="utf-8") as stream:
            for row in frames:
                _line(stream, row)
        if groups is not None:
            with (target / "multiview_index.jsonl").open("x", encoding="utf-8") as stream:
                for row in groups:
                    _line(stream, row)
        training_count = valid_count = 0
        training_reasons = Counter()
        image_ages = []
        with (target / "training_index.jsonl").open("x", encoding="utf-8") as stream:
            for row in _training_rows(frames if groups is None else groups, states, commands, manifest, fps,
                                     round(max_image_age_ms * 1e6), round(max_gripper_age_ms * 1e6),
                                     stream=streams[0] if multiview else "rgb"):
                _line(stream, row)
                training_count += 1
                valid_count += row["training_valid"]
                training_reasons.update(row["invalid_reasons"])
                if row["image_age_ms"] is not None:
                    image_ages.append(row["image_age_ms"])
        frame_reasons = Counter(reason for r in frames for reason in r["invalid_reasons"])
        stream_quality = {view: {name: _stream_quality([r for r in frames_by_camera[view] if r["stream"] == name])
                                 for name in ("rgb", "depth")} for view in cameras}
        after = [_fingerprint(p) for p in sources]
        if before != after:
            raise RuntimeError("Source files changed during alignment; output is not valid")
        for frame in frames:
            if frame["media_signature"] is not None and _media_signature(_image_path(episode, frame["file"])) != frame["media_signature"]:
                raise RuntimeError("An image changed during alignment; output is not valid")
        calibrated = bool(frames) and all(r["physical_time_verified"] for r in frames)
        report.update(result="completed", physical_time_verified=calibrated,
            training_ready=valid_count > 0, training_samples=training_count, training_valid_samples=valid_count,
            training_invalid_reasons=dict(training_reasons), alignment_invalid_reasons=dict(frame_reasons),
            states=dict(states.counts), state_intervals_ms=_stats(states.intervals_ms),
            joint_query_intervals_ms=_stats(states.query_intervals_ms), streams=stream_quality[camera_id],
            automatic_return_home_ranges=[dict(started_ns=start, finished_ns=end)
                                          for start, end in commands.return_home_ranges.items()],
            calibration_issues=sorted({reason for r in frames for reason in r["calibration_reasons"]}),
            dataset_issues=[f"{name}_stream_missing" for name in (streams if multiview else ("rgb",))
                            if not stream_quality[camera_id][name]["frames"]],
            training_image_age_ms=_stats(image_ages),
            note="Interpolation gaps and receipt delays are not bounds on physical synchronization error.")
        if groups is not None:
            report["camera_streams"] = stream_quality
            report["camera_pairing"] = _multiview_quality(groups)
            third = len(groups)//3
            report["camera_pairing_by_episode_third"] = {
                "first": _multiview_quality(groups[:third]),
                "middle": _multiview_quality(groups[third:2*third]),
                "last": _multiview_quality(groups[2*third:])}
        _write_json(target / "time_quality.json", report)
    except BaseException as exc:
        report.update(result="failed", training_ready=False, error=f"{type(exc).__name__}: {exc}")
        _write_json(target / "time_quality.json", report)
        raise
    return report
