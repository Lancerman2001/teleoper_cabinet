"""Numerical, causal, failure, and provenance checks; no hardware is opened."""
from copy import deepcopy
import io
import json
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import numpy as np

from teleop_toolkit.cli import main
from teleop_toolkit.control import Decision
from teleop_toolkit.recording import SessionRecorder
from teleop_toolkit.runtime import dispatch
from teleop_toolkit.time_alignment import (
    Calibration, Commands, StateHistory, align_episode, calibration_template,
)
from teleop_toolkit.timebase import CLOCK_DOMAIN, gripper_timing, state_timing, xr_timing


BASE = 9_100_000_000_000_000  # Larger than float64's exact integer range.
MS = 1_000_000


def write_json(path, data):
    path.write_text(json.dumps(data) + "\n")


def write_rows(path, rows):
    path.write_text("".join(json.dumps(row) + "\n" for row in rows))


def rows(path):
    return [json.loads(line) for line in path.read_text().splitlines()]


class Fixture(unittest.TestCase):
    def setUp(self):
        temporary = tempfile.TemporaryDirectory()
        self.addCleanup(temporary.cleanup)
        self.root = Path(temporary.name)
        self.episode = self.root / "episode"
        self.episode.mkdir()
        (self.episode / "rgb").mkdir()
        self.manifest = dict(finished=True, result="completed", data_complete=True, mode="rgb",
            actual_start_ns=BASE, config={"robot": {"model": "test-arm"}},
            recording_clock={"host_boot_id": "test-boot"},
            camera={"device": {"serial": "test-camera", "firmware": "test-fw"},
                    "streams": {"rgb": {"width": 2, "height": 2, "fps": 30, "format": "bgr8"}}})
        self.states = []
        for index in range(26):
            stamp = BASE + index * 20 * MS
            grip_sample = BASE + (index // 5 * 100 - 20) * MS
            self.states.append(dict(state_index=index, state_timestamp_ns=stamp,
                robot_read_finished_ns=stamp + 3 * MS,
                joint_query_started_ns=stamp - MS, joint_query_finished_ns=stamp + MS,
                joint_deg=[index * .2 + j for j in range(6)], xr_connection_generation=1,
                gripper={"actpos": 500, "sampled_at_monotonic_ns": grip_sample + MS},
                gripper_timing={"sample_timestamp_ns": grip_sample, "available_timestamp_ns": grip_sample + MS}))
        self.frames = []
        for index in range(1, 13):
            stamp = BASE + (index * 1_000_000_000 + 15) // 30
            filename = f"rgb/{index:08d}.jpg"
            # Timing indices only require file existence; no image decoding is tested here.
            (self.episode / filename).write_bytes(b"synthetic fixture, not camera data")
            self.frames.append(dict(frame_index=index - 1, stream="rgb", file=filename,
                timestamp_ns=stamp, pc_received_ns=stamp + 8 * MS,
                timestamp_source="sdk_global_time_to_pc_monotonic", xr_connection_generation=1,
                metadata={"timestamp_mapping_valid": True, "timestamp_segment": 0,
                          "capture_generation": 1, "clock_epoch": 0}))
        self.events = [dict(event="gripper_command", position=800, started_ns=BASE - 10 * MS,
                            finished_ns=BASE - 9 * MS, sdk_acknowledged=True)]
        for index in range(26):
            stamp = BASE + (index * 20 + 5) * MS
            self.events.append(dict(event="arm_command", command_id=index + 1, backend="joint",
                joint_deg=[50 + index + j for j in range(6)], started_ns=stamp,
                finished_ns=stamp + MS, sdk_acknowledged=True))
        self.save()

    def save(self):
        write_json(self.episode / "episode.json", self.manifest)
        write_rows(self.episode / "states.jsonl", self.states)
        write_rows(self.episode / "frames.jsonl", self.frames)
        write_rows(self.episode / "events.jsonl", self.events)

    def calibration(self, **updates):
        data = calibration_template(self.manifest)
        data.update(physical_verified=True, method="synthetic test evidence", evidence="fixture only")
        data["streams"]["rgb"].update(residual_p95_ms=5, residual_max_ms=10)
        data.update(updates)
        path = self.root / "calibration.json"
        write_json(path, data)
        return path

    def align(self, name="output", **kwargs):
        destination = self.root / name
        report = align_episode(self.episode, output=destination, **kwargs)
        return report, rows(destination / "alignment.jsonl"), rows(destination / "training_index.jsonl")


class AlignmentTests(Fixture):
    def named_views(self, offsets, *, mode="rgb"):
        camera = self.manifest.pop("camera")
        self.manifest.update(cameras={}, mode=mode)
        source = self.frames
        self.frames = []
        streams = ("rgb", "depth") if mode == "rgbd" else (mode,)
        for name, offset in offsets.items():
            self.manifest["cameras"][name] = deepcopy(camera)
            self.manifest["cameras"][name]["device"]["serial"] = name
            for stream in streams:
                (self.episode / name / stream).mkdir(parents=True)
                for frame in source:
                    number = frame["frame_index"] + 1
                    filename = f"{name}/{stream}/{number:08d}.{'jpg' if stream == 'rgb' else 'png'}"
                    (self.episode / filename).write_bytes(b"frame fixture")
                    delta = (offset + (3 if stream == "depth" and mode == "rgbd" else 0)) * MS
                    self.frames.append(dict(frame, camera_id=name, stream=stream, file=filename,
                        frame_number=number, frame_index=len(self.frames),
                        timestamp_ns=frame["timestamp_ns"]+delta, pc_received_ns=frame["pc_received_ns"]+delta))
        self.save()

    def test_multiview_checks_group_span_and_keeps_frame_times(self):
        self.named_views({"cam1": 0, "cam2": -12, "cam3": 12})
        report, aligned, _ = self.align(multiview=True)
        groups = rows(self.root / "output" / "multiview_index.jsonl")
        self.assertEqual(report["reference_camera"], "cam1")
        self.assertEqual(len(aligned), 36)
        self.assertEqual(report["camera_pairing"]["groups_within_span"], 0)
        for group in groups:
            self.assertEqual(group["camera_span_ms"], 24)
            self.assertIn("camera_group_span_exceeded", group["invalid_reasons"])
            self.assertEqual(group["views"]["cam2/rgb"]["delta_ms"], -12)
            self.assertEqual(group["views"]["cam3/rgb"]["delta_ms"], 12)
            self.assertAlmostEqual(group["joint_deg"][0] - group["views"]["cam2/rgb"]["joint_deg"][0], .12)

    def test_multiview_rgbd_waits_for_all_streams_and_requires_each_camera_calibration(self):
        self.named_views({"cam1": 0, "cam2": 8}, mode="rgbd")
        self.align("templates", multiview=True)
        paths = {}
        for camera in ("cam1", "cam2"):
            template = json.loads((self.root / "templates" / f"calibration_template-{camera}.json").read_text())
            template.update(physical_verified=True, method="synthetic", evidence="test fixture")
            for stream in template["streams"].values():
                stream.update(residual_p95_ms=1, residual_max_ms=2)
            paths[camera] = self.root / f"{camera}.json"
            write_json(paths[camera], template)
        report, _, _ = self.align("partial", multiview=True, camera_calibrations={"cam1": paths["cam1"]})
        self.assertFalse(report["training_ready"])
        report, _, training = self.align(multiview=True, camera_calibrations=paths)
        self.assertTrue(report["training_ready"])
        self.assertEqual(report["camera_pairing"]["rgb_depth_delta_ms"]["cam2"]["p95"], 3)
        valid = [row for row in training if row["training_valid"]]
        self.assertTrue(valid)
        for row in valid:
            self.assertEqual(row["camera_span_ms"], 11)
            self.assertEqual(row["views"]["cam1/depth"]["delta_ms"], 3)
            self.assertTrue(all(view["available_timestamp_ns"] <= row["decision_timestamp_ns"]
                                for view in row["views"].values()))

    def test_depth_only_multiview_and_return_exclusion(self):
        self.named_views({"cam2": 0}, mode="depth")
        started, finished = BASE + 116*MS, BASE + 190*MS
        self.events.extend((dict(event="return_home_started", pc_monotonic_ns=started),
                            dict(event="return_home_finished", started_ns=started, pc_monotonic_ns=finished)))
        self.save()
        report, _, training = self.align(multiview=True)
        self.assertEqual(report["reference_camera"], "cam2")
        self.assertEqual(report["automatic_return_home_ranges"], [dict(started_ns=started, finished_ns=finished)])
        groups = rows(self.root / "output" / "multiview_index.jsonl")
        self.assertTrue(any(row["alignment_valid"] and row["stream"] == "depth" for row in groups))
        excluded = [row for row in training if "automatic_return_home" in row["invalid_reasons"]]
        self.assertTrue(excluded)
        self.assertTrue(all(not row["training_valid"] and row["action"] is None for row in excluded))

    def test_named_view_uses_its_own_frame_time_and_calibration_binding(self):
        second_camera = deepcopy(self.manifest['camera'])
        second_camera['device']['serial'] = 'second-camera'
        self.manifest['cameras'] = {'cam1': self.manifest.pop('camera'), 'cam2': second_camera}
        mixed = []
        for frame in self.frames:
            mixed.extend((dict(frame, camera_id='cam1', frame_index=len(mixed)),
                          dict(frame, camera_id='cam2', frame_index=len(mixed)+1,
                               timestamp_ns=frame['timestamp_ns']+5*MS,
                               pc_received_ns=frame['pc_received_ns']+5*MS)))
        self.frames = mixed
        self.save()
        first, first_frames, _ = self.align('first')
        second, second_frames, _ = self.align('second', camera='cam2')
        self.assertEqual((first['camera_id'], second['camera_id']), ('cam1', 'cam2'))
        self.assertEqual(len(first_frames), len(mixed)//2)
        self.assertEqual(len(second_frames), len(mixed)//2)
        self.assertTrue(all(row['alignment_valid'] for row in first_frames + second_frames))
        for a, b in zip(first_frames, second_frames):
            self.assertEqual(b['sample_timestamp_ns'] - a['sample_timestamp_ns'], 5*MS)
            self.assertAlmostEqual(b['joint_deg'][0] - a['joint_deg'][0], .05)
        template = json.loads((self.root / 'second' / 'calibration_template.json').read_text())
        self.assertEqual(template['valid_for']['camera_serial'], 'second-camera')

    def test_linear_motion_is_interpolated_at_frame_time_without_altering_raw_streams(self):
        before = {p.name: p.read_bytes() for p in self.episode.glob("*.json*")}
        report, aligned, training = self.align()
        self.assertTrue(all(row["alignment_valid"] for row in aligned))
        for row in aligned:
            elapsed = (row["sample_timestamp_ns"] - BASE) / 1e9
            np.testing.assert_allclose(row["joint_deg"], [elapsed * 10 + j for j in range(6)], atol=1e-10)
            self.assertLessEqual(row["state_span_ms"], 20)
        self.assertEqual(before, {p.name: p.read_bytes() for p in self.episode.glob("*.json*")})
        self.assertEqual(report["state_intervals_ms"]["p50"], 20)
        self.assertFalse(report["physical_time_verified"])
        self.assertFalse(report["training_ready"])
        self.assertTrue(training)
        self.assertTrue(all("physical_calibration_missing" in r["invalid_reasons"] for r in training))

    def test_causal_training_grid_never_uses_data_before_its_availability(self):
        report, aligned, training = self.align(calibration=self.calibration())
        self.assertTrue(report["training_ready"])
        lookup = {r["alignment_index"]: r for r in aligned}
        previous = None
        for row in training:
            self.assertTrue(row["training_valid"], row["invalid_reasons"])
            stamp = row["decision_timestamp_ns"]
            frame = lookup[row["alignment_index"]]
            self.assertLessEqual(frame["available_timestamp_ns"], stamp)
            self.assertLessEqual(frame["sample_timestamp_ns"], stamp)
            self.assertTrue(all(v <= stamp for v in frame["state_available_ns"]))
            self.assertLessEqual(row["gripper_feedback"]["available_timestamp_ns"], stamp)
            self.assertGreaterEqual(row["action"]["arm_command"]["started_ns"], stamp)
            self.assertLess(row["action"]["arm_command"]["started_ns"], row["interval_end_ns"])
            self.assertGreater(row["action"]["joint_deg"][0], 50)  # Command, not measured dq.
            if previous is not None:
                self.assertIn(stamp - previous, (33_333_333, 33_333_334))
            previous = stamp

    def test_late_joint_feedback_delays_the_complete_observation(self):
        for row in self.states:
            row["robot_read_finished_ns"] += 70 * MS
        self.save()
        _, aligned, training = self.align(calibration=self.calibration())
        lookup = {r["alignment_index"]: r for r in aligned}
        for row in training:
            if row["alignment_index"] is not None:
                chosen = lookup[row["alignment_index"]]
                self.assertLessEqual(max(chosen["state_available_ns"]), row["decision_timestamp_ns"])

    def test_long_state_gap_is_not_interpolated(self):
        self.states = [r for r in self.states if not BASE + 80 * MS <= r["state_timestamp_ns"] <= BASE + 200 * MS]
        self.save()
        _, aligned, _ = self.align()
        middle = [r for r in aligned if BASE + 60 * MS < r["sample_timestamp_ns"] < BASE + 220 * MS]
        self.assertTrue(middle)
        self.assertTrue(all(not r["alignment_valid"] for r in middle))
        self.assertTrue(all("no_bracketing_state" in r["invalid_reasons"] for r in middle))

    def test_joint_jump_and_connection_change_split_state_history(self):
        for change in ("jump", "connection"):
            altered = deepcopy(self.states)
            if change == "jump":
                for row in altered[2:]:
                    row["joint_deg"] = [v + 31 for v in row["joint_deg"]]
            else:
                for row in altered[2:]:
                    row["xr_connection_generation"] = 2
            write_rows(self.episode / "states.jsonl", altered)
            history = StateHistory(self.episode / "states.jsonl", 50 * MS)
            result, reason = history.pair(BASE + 33 * MS, 1)
            self.assertIsNone(result)
            self.assertEqual(reason, "no_bracketing_state")

    def test_time_regression_cannot_create_an_ambiguous_pair(self):
        altered = deepcopy(self.states)
        altered[4:8] = deepcopy(altered[:4])
        write_rows(self.episode / "states.jsonl", altered)
        history = StateHistory(self.episode / "states.jsonl", 50 * MS)
        result, reason = history.pair(BASE + 33 * MS, 1)
        self.assertIsNone(result)
        self.assertEqual(reason, "ambiguous_state_segment")

    def test_camera_fallback_and_clock_segment_change_are_visible(self):
        self.frames[2]["metadata"]["timestamp_mapping_valid"] = False
        self.frames[2]["timestamp_source"] = "pc_received_fallback"
        self.frames[3]["metadata"]["timestamp_segment"] = 1
        self.save()
        _, aligned, training = self.align(calibration=self.calibration())
        self.assertIn("camera_clock_mapping_unverified_or_fallback", aligned[2]["invalid_reasons"])
        self.assertFalse(aligned[2]["physical_time_verified"])
        self.assertFalse(aligned[3]["physical_time_verified"])
        self.assertIn("camera_clock_segment_requires_revalidation", aligned[3]["calibration_reasons"])
        self.assertTrue(any(not row["training_valid"] for row in training))

    def test_calibration_is_bound_to_the_stable_segment_after_warmup(self):
        self.manifest["warmup_last_frames"] = {"rgb": {"timestamp_segment": 2, "capture_generation": 1}}
        for frame in self.frames:
            frame["metadata"]["timestamp_segment"] = 2
        self.save()
        report, aligned, _ = self.align(calibration=self.calibration())
        self.assertTrue(report["training_ready"])
        self.assertTrue(all(r["physical_time_verified"] for r in aligned))

    def test_rgb_and_depth_are_paired_at_their_own_timestamps(self):
        self.manifest["mode"] = "rgbd"
        depth = deepcopy(self.frames[0])
        depth["frame_index"] = 100
        depth["stream"] = "depth"
        depth["timestamp_ns"] += 5 * MS
        depth["pc_received_ns"] += 5 * MS
        self.frames.append(depth)
        self.save()
        _, aligned, _ = self.align()
        self.assertAlmostEqual(aligned[-1]["joint_deg"][0] - aligned[0]["joint_deg"][0], .05)

    def test_missing_images_in_old_dataset_cannot_be_reported_training_ready(self):
        for file in (self.episode / "rgb").glob("*.jpg"):
            file.unlink()
        report, aligned, _ = self.align(calibration=self.calibration())
        self.assertFalse(report["training_ready"])
        self.assertTrue(all("image_file_missing_or_outside_episode" in r["invalid_reasons"] for r in aligned))

    def test_frame_paths_cannot_escape_episode(self):
        external = self.root / "external.jpg"
        external.write_bytes(b"not an episode image")
        self.frames[0]["file"] = "../external.jpg"
        self.save()
        _, aligned, _ = self.align()
        self.assertFalse(aligned[0]["alignment_valid"])

    def test_calibration_offset_has_a_documented_sign(self):
        path = self.calibration()
        data = json.loads(path.read_text())
        data["streams"]["rgb"]["offset_ns"] = -5 * MS
        write_json(path, data)
        _, aligned, _ = self.align(calibration=path)
        for row in aligned:
            self.assertEqual(row["sample_timestamp_ns"], row["raw_frame_timestamp_ns"] - 5 * MS)
            expected = (row["sample_timestamp_ns"] - BASE) / 1e9 * 10
            self.assertAlmostEqual(row["joint_deg"][0], expected)

    def test_unverified_mismatched_or_inaccurate_calibration_does_not_pass(self):
        for name in ("unverified", "mismatched", "inaccurate", "no_evidence"):
            path = self.calibration()
            data = json.loads(path.read_text())
            if name == "unverified":
                data["physical_verified"] = False
            elif name == "mismatched":
                data["valid_for"]["camera_serial"] = "other"
            elif name == "inaccurate":
                data["streams"]["rgb"].update(residual_p95_ms=25, residual_max_ms=30)
            else:
                data["evidence"] = None
            write_json(path, data)
            report, _, _ = self.align(name, calibration=path)
            self.assertFalse(report["training_ready"])
            self.assertFalse(report["physical_time_verified"])

    def test_no_future_image_is_used_during_long_image_gap(self):
        self.frames = self.frames[:2] + self.frames[-2:]
        self.save()
        _, _, training = self.align(calibration=self.calibration(), max_image_age_ms=50)
        stale = [r for r in training if r["image_age_ms"] is not None and r["image_age_ms"] > 50]
        self.assertTrue(stale)
        self.assertTrue(all(not r["training_valid"] for r in stale))
        self.assertTrue(all(r["observation_available_ns"] is None or
                            r["observation_available_ns"] <= r["decision_timestamp_ns"] for r in training))

    def test_depth_is_aligned_independently_but_not_substituted_for_rgb(self):
        self.manifest["mode"] = "depth"
        for frame in self.frames:
            frame["stream"] = "depth"
        self.save()
        report, aligned, training = self.align()
        self.assertTrue(all(r["alignment_valid"] for r in aligned))
        self.assertEqual(training, [])
        self.assertFalse(report["training_ready"])

    def test_unfinished_episodes_and_existing_outputs_are_rejected(self):
        self.manifest["finished"] = False
        self.save()
        with self.assertRaisesRegex(ValueError, "Finish recording"):
            self.align()
        self.manifest["finished"] = True
        self.save()
        self.align()
        with self.assertRaises(FileExistsError):
            self.align()

    def test_action_interval_cannot_cross_recording_stop_boundary(self):
        self.manifest["requested_stop_ns"] = BASE + 380 * MS
        self.save()
        _, _, training = self.align(calibration=self.calibration())
        after = [r for r in training if r["interval_end_ns"] > self.manifest["requested_stop_ns"]]
        self.assertTrue(after)
        self.assertTrue(all("action_interval_outside_episode" in r["invalid_reasons"] for r in after))

    def test_gripper_feedback_is_not_filled_indefinitely(self):
        for row in self.states:
            row["gripper_timing"] = dict(sample_timestamp_ns=BASE - 20 * MS,
                                         available_timestamp_ns=BASE - 19 * MS)
        self.save()
        _, _, training = self.align(calibration=self.calibration(), max_gripper_age_ms=50)
        self.assertTrue(all(not r["training_valid"] for r in training))
        self.assertTrue(all("gripper_feedback_missing_or_stale" in r["invalid_reasons"] for r in training))

    def test_failed_episode_is_not_accepted_from_a_stale_complete_flag(self):
        self.manifest["result"] = "failed"
        self.save()
        report, _, training = self.align(calibration=self.calibration())
        self.assertFalse(report["training_ready"])
        self.assertTrue(all("episode_not_complete" in r["invalid_reasons"] for r in training))

    def test_image_replacement_during_alignment_is_detected(self):
        from teleop_toolkit import time_alignment
        original = time_alignment._training_rows
        def mutate(*args, **kwargs):
            yield from original(*args, **kwargs)
            (self.episode / self.frames[0]["file"]).write_bytes(b"changed")
        with patch("teleop_toolkit.time_alignment._training_rows", mutate):
            with self.assertRaisesRegex(RuntimeError, "An image changed"):
                self.align()

    def test_episode_writer_exposes_sample_and_availability_in_the_index(self):
        from teleop_toolkit.episode_recording import _EpisodeWriter
        from teleop_toolkit.realsense_capture import CameraFrame
        from teleop_toolkit.timebase import state_timing
        destination = self.root / "writer-roundtrip"
        writer = _EpisodeWriter(destination, "rgb", self.manifest, {}, BASE)
        writer.ready(self.manifest["camera"], BASE)
        for row in self.states:
            row = dict(row, state_timing=state_timing(row))
            writer.add_state(row)
        for index, frame in enumerate(self.frames):
            camera = CameraFrame("rgb", np.zeros((2, 2, 3), dtype=np.uint8), index + 1,
                1000 + index * 33.3, "global_time", frame["pc_received_ns"], frame["timestamp_ns"],
                frame["timestamp_source"], dict(frame["metadata"], pc_available_ns=frame["pc_received_ns"] + MS))
            writer.add_frame(camera)
        writer.finish("operator_stop")
        captured = rows(destination / "frames.jsonl")
        self.assertEqual(captured[0]["frame_timing"]["sample_timestamp_ns"], self.frames[0]["timestamp_ns"])
        self.assertEqual(captured[0]["frame_timing"]["available_timestamp_ns"], self.frames[0]["pc_received_ns"] + MS)
        report = align_episode(destination, output=self.root / "writer-output")
        self.assertEqual(report["streams"]["rgb"]["aligned"], len(self.frames))
        self.assertFalse(report["training_ready"])

    def test_cli_is_offline_and_does_not_need_a_robot_configuration(self):
        destination = self.root / "cli-output"
        with patch("teleop_toolkit.cli.load_config", side_effect=AssertionError("robot config read")), \
                patch("sys.stdout", new_callable=io.StringIO):
            main(["align-episode", str(self.episode), "--output", str(destination)])
        self.assertTrue((destination / "time_quality.json").is_file())

    def test_source_mutation_during_export_is_detected(self):
        from teleop_toolkit import time_alignment
        original = time_alignment._training_rows
        def mutate(*args, **kwargs):
            yield from original(*args, **kwargs)
            with (self.episode / "events.jsonl").open("a") as stream:
                stream.write('{}\n')
        with patch("teleop_toolkit.time_alignment._training_rows", mutate):
            with self.assertRaisesRegex(RuntimeError, "Source files changed"):
                self.align()
        report = json.loads((self.root / "output/time_quality.json").read_text())
        self.assertEqual(report["result"], "failed")
        self.assertFalse(report["training_ready"])


class ActionTests(Fixture):
    def test_measured_state_and_command_attempt_are_not_action_labels(self):
        self.events = [dict(event="command_attempt", joint_deg=[100] * 6, pc_monotonic_ns=BASE)]
        self.save()
        report, _, training = self.align(calibration=self.calibration())
        self.assertFalse(report["training_ready"])
        self.assertTrue(all("acknowledged_arm_target_missing" in r["invalid_reasons"] for r in training))

    def test_latched_target_is_invalidated_by_stop(self):
        self.events = self.events[:2] + [dict(event="stop_requested", pc_monotonic_ns=BASE + 40 * MS)]
        self.save()
        commands = Commands(self.episode / "events.jsonl")
        action, reasons = commands.action(BASE + 20 * MS, BASE + 30 * MS)
        self.assertEqual(action["source"], "latched_target")
        action, reasons = commands.action(BASE + 50 * MS, BASE + 60 * MS)
        self.assertIsNone(action)
        self.assertIn("arm_target_invalidated_by_stop", reasons)

    def test_failed_command_cannot_be_used_as_action(self):
        self.events[5]["sdk_acknowledged"] = False
        self.save()
        commands = Commands(self.episode / "events.jsonl")
        action, reasons = commands.action(BASE + 80 * MS, BASE + 100 * MS)
        self.assertIsNone(action)
        self.assertEqual(reasons, ["unacknowledged_arm_command"])

    def test_worker_gripper_uses_actual_sdk_interval_not_queue_admission(self):
        self.events[0] = dict(event="gripper_completed", position=700, kind="move",
            started_ns=BASE - 100 * MS, finished_ns=BASE - MS,
            command_started_ns=BASE - 5 * MS, command_finished_ns=BASE - MS, sdk_return_code=0)
        self.save()
        commands = Commands(self.episode / "events.jsonl")
        action, reasons = commands.action(BASE + 60 * MS, BASE + 80 * MS)
        self.assertEqual(reasons, [])
        self.assertEqual(action["gripper_command"]["started_ns"], BASE - 5 * MS)


class RecordingTimeTests(unittest.TestCase):
    def test_query_midpoint_and_peripheral_availability_are_separate(self):
        timing = state_timing(dict(joint_query_started_ns=100, joint_query_finished_ns=120,
                                  robot_read_started_ns=90, robot_read_finished_ns=900))
        self.assertEqual(timing["sample_timestamp_ns"], 110)
        self.assertEqual(timing["available_timestamp_ns"], 900)
        self.assertEqual(timing["query_interval_ns"], 20)
        self.assertIsNone(timing["controller_cache_age_ns"])

    def test_vr_sdk_clock_is_not_falsely_declared_pc_clock(self):
        timing = xr_timing(SimpleNamespace(timestamp_ns=10, pc_read_started_ns=100, pc_read_finished_ns=120))
        self.assertEqual(timing["source_timestamp_ns"], 10)
        self.assertEqual(timing["available_timestamp_ns"], 120)
        self.assertFalse(timing["timestamp_mapping_valid"])
        self.assertIsNone(timing["sample_timestamp_ns"])

    def test_gripper_retains_its_own_sample_time(self):
        timing = gripper_timing(dict(sample_timestamp_ns=100, sampled_at_monotonic_ns=120))
        self.assertEqual(timing["sample_timestamp_ns"], 100)
        self.assertEqual(timing["available_timestamp_ns"], 120)

    def test_recording_saves_clock_origin_sample_availability_and_write_time(self):
        for asynchronous in (False, True):
            with tempfile.TemporaryDirectory() as directory:
                recorder = SessionRecorder(directory, {}, telemetry_config={"async": asynchronous})
                recorder.state(dict(pc_monotonic_ns=1000, state_timestamp_ns=110,
                    joint_query_started_ns=100, joint_query_finished_ns=120, robot_read_finished_ns=200,
                    joint_deg=[0] * 6, gripper={"actpos": 1, "sampled_at_monotonic_ns": 80}))
                recorder.close(result="completed")
                row = rows(recorder.path / "states.jsonl")[0]
                self.assertEqual(row["state_timing"]["sample_timestamp_ns"], 110)
                self.assertEqual(row["state_timing"]["available_timestamp_ns"], 200)
                self.assertGreaterEqual(row["log_write_started_ns"], row["log_submitted_ns"])
                self.assertEqual(recorder.metadata["recording_clock"]["domain"], CLOCK_DOMAIN)

    def test_dispatch_records_successful_and_failed_sdk_send_intervals(self):
        plan = SimpleNamespace(accepted=True, joint_deg=np.zeros(6), pose=None)
        for fail in (False, True):
            robot = Mock()
            if fail:
                robot.send_joint.side_effect = RuntimeError("synthetic SDK failure")
            captured = []
            recorder = SimpleNamespace(event=lambda row: captured.append(row))
            counters = dict(arm_tx=0, gripper_tx=0)
            decision = Decision("ACTIVE", "accepted", plan=plan)
            if fail:
                with self.assertRaisesRegex(RuntimeError, "synthetic SDK failure"):
                    dispatch(decision, robot, "joint", True, counters, recorder=recorder)
            else:
                dispatch(decision, robot, "joint", True, counters, recorder=recorder)
            self.assertEqual(captured[0]["event"], "arm_command")
            self.assertEqual(captured[0]["sdk_acknowledged"], not fail)
            self.assertGreaterEqual(captured[0]["finished_ns"], captured[0]["started_ns"])
            self.assertIsNone(captured[0]["physical_execution_timestamp_ns"])
            self.assertEqual(counters["arm_tx"], 0 if fail else 1)


if __name__ == "__main__":
    unittest.main()
