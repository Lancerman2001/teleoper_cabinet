"""Episode files and real spawned workers using synthetic arrays only."""
from dataclasses import dataclass
import json
import os
from pathlib import Path
import tempfile
import time
import unittest

import numpy as np

from teleop_toolkit.config import load_config
from teleop_toolkit.episode_recording import EpisodeRecorder, _EpisodeWriter, _WarmupTracker
from teleop_toolkit.trial_launcher import DEFAULT_TEMPLATE


@dataclass
class FakeFrame:
    stream: str
    image: np.ndarray
    frame_number: int
    device_timestamp_ms: float
    timestamp_domain: str
    pc_received_ns: int
    timestamp_ns: int
    timestamp_source: str = "synthetic_PC_monotonic"
    metadata: dict = None


class FakeCapture:
    """Picklable spawn fixture. It never imports or connects to an SDK."""
    def __init__(self, config, mode):
        self.config, self.mode, self.n = config, mode, 0

    def start(self):
        if self.config.get("start_marker"):
            Path(self.config["start_marker"]).write_text("inside synthetic start")
        time.sleep(self.config.get("start_delay_s", 0))
        if self.config.get("start_error"):
            raise RuntimeError("synthetic start failure")
        return {"synthetic": True, "pid": os.getpid(), "mode": self.mode,
                "depth_scale_m": .001, "hardware_synchronized": False,
                "device": {"serial": self.config.get("serial")}}

    def read(self, timeout_ms=100):
        time.sleep(self.config.get("read_delay_s", .01))
        self.n += 1
        if self.n > self.config.get("fail_after", 100000):
            raise RuntimeError("synthetic camera failure")
        if self.n >= self.config.get("write_failure_after", 100000):
            import cv2
            if not hasattr(self, "original_imwrite"):
                self.original_imwrite = cv2.imwrite
                cv2.imwrite = lambda *args, **kwargs: False
        if self.config.get("stall"):
            return []
        now = time.monotonic_ns()
        streams = ("rgb", "depth") if self.mode == "rgbd" else (self.mode,)
        if self.config.get("only_stream"):
            streams = tuple(stream for stream in streams if stream == self.config["only_stream"])
        if self.n <= self.config.get("depth_delay_frames", 0):
            streams = tuple(stream for stream in streams if stream != "depth")
        if self.n > self.config.get("drop_depth_after", 100000):
            streams = tuple(stream for stream in streams if stream != "depth")
        return [FakeFrame(stream, np.zeros((8, 12, 3), np.uint8) if stream == "rgb"
                          else np.full((8, 12), 1234, np.uint16), self.n,
                          now / 1e6, "synthetic", now, now - (100 if stream == "rgb" else 0),
                          metadata={"synthetic": True}) for stream in streams]

    def close(self):
        if hasattr(self, "original_imwrite"):
            import cv2
            cv2.imwrite = self.original_imwrite
        time.sleep(self.config.get("close_delay_s", 0))
        if self.config.get("close_error"):
            raise RuntimeError("synthetic close failure")


def read_rows(path):
    return [json.loads(line) for line in Path(path).read_text().splitlines()]


class WarmupTests(unittest.TestCase):
    def frame(self, stream, number, received, segment=0, generation=1):
        return FakeFrame(stream, np.zeros((2, 3), np.uint16), number, 0., "synthetic",
                         received, received, metadata={"timestamp_segment": segment,
                                                       "capture_generation": generation})

    def test_all_selected_streams_need_three_recent_frames(self):
        tracker = _WarmupTracker(("rgb", "depth"), 30)
        base = 1_000_000_000
        for i in range(3):
            tracker.observe(self.frame("rgb", i, base + i * 30_000_000))
        self.assertFalse(tracker.ready(base + 60_000_000))
        for i in range(3):
            tracker.observe(self.frame("depth", i, base + i * 30_000_000))
        self.assertTrue(tracker.ready(base + 60_000_000))
        self.assertFalse(tracker.ready(base + 260_000_001))

    def test_counter_segment_generation_or_receive_gap_restart_run(self):
        for field in ("counter", "segment", "generation", "gap"):
            with self.subTest(field=field):
                tracker = _WarmupTracker(("depth",), 30)
                tracker.observe(self.frame("depth", 10, 1_000_000_000))
                tracker.observe(self.frame("depth", 11, 1_030_000_000))
                number = 0 if field == "counter" else 12
                segment = 1 if field == "segment" else 0
                generation = 2 if field == "generation" else 1
                received = 1_300_000_000 if field == "gap" else 1_060_000_000
                tracker.observe(self.frame("depth", number, received, segment, generation))
                self.assertFalse(tracker.ready(received))
                self.assertEqual(tracker.last["depth"]["consecutive_frames"], 1)
                for i in (1, 2):
                    tracker.observe(self.frame("depth", number + i, received + i * 30_000_000,
                                               segment, generation))
                self.assertTrue(tracker.ready(received + 60_000_000))
                self.assertEqual(tracker.last["depth"]["reset_count"], 1)
                self.assertTrue(tracker.metadata()["warmup_last_frames"]["depth"]["last_reset_reasons"])

    def test_initial_transient_depth_cannot_prime_later_reset_frames(self):
        tracker = _WarmupTracker(("rgb", "depth"), 30)
        tracker.observe(self.frame("depth", 90, 1_000_000_000))
        for i in range(3):
            tracker.observe(self.frame("rgb", i, 1_900_000_000 + i * 30_000_000))
        self.assertFalse(tracker.ready(1_960_000_000))
        tracker.observe(self.frame("depth", 0, 1_960_000_000, segment=1))
        tracker.observe(self.frame("depth", 1, 1_990_000_000, segment=1))
        self.assertFalse(tracker.ready(1_990_000_000))
        tracker.observe(self.frame("depth", 2, 2_020_000_000, segment=1))
        self.assertTrue(tracker.ready(2_020_000_000))
        last = tracker.metadata()["warmup_last_frames"]["depth"]
        self.assertEqual((last["frame_number"], last["timestamp_segment"], last["consecutive_frames"]), (2, 1, 3))


class WriterTests(unittest.TestCase):
    def writer(self, directory, mode="rgbd", **options):
        writer = _EpisodeWriter(Path(directory) / "episode", mode, {"synthetic": True}, options, 1)
        writer.ready({"synthetic": True, "depth_scale_m": .001}, 1_000_000_000)
        self.addCleanup(writer.abandon)
        return writer

    def state(self, writer, stamp, q, command=None):
        writer.add_state(dict(state_timestamp_ns=stamp, joint_deg=[q] * 6,
                              command_joint_deg=None if command is None else [command] * 6,
                              demonstration_valid=False, actual_pose={"position": [0, 0, 0]}))

    def test_delta_baseline_gaps_resets_jumps_and_original_origin(self):
        with tempfile.TemporaryDirectory() as directory:
            writer = self.writer(directory, max_joint_delta_deg=30)
            for stamp, q, command in [(1_000_000_000, 170, 180), (1_020_000_000, 171, 183),
                                       (1_200_000_000, 173, 185), (1_220_000_000, 174, 186),
                                       (1_210_000_000, 175, 187), (1_230_000_000, -179, 188),
                                       (1_250_000_000, -178, 189)]:
                self.state(writer, stamp, q, command)
            rows = read_rows(writer.path / "states.jsonl")
            self.assertIsNone(rows[0]["measured_dq_deg"])
            self.assertTrue(rows[0]["delta_baseline"])
            self.assertEqual(rows[1]["measured_dq_deg"], [1.] * 6)
            self.assertEqual(rows[1]["command_dq_deg"], [3.] * 6)
            self.assertEqual(rows[2]["delta_baseline_reason"], "state_time_gap")
            self.assertIsNone(rows[2]["measured_dq_deg"])
            self.assertEqual(rows[3]["measured_dq_from_first_deg"], [4.] * 6)
            self.assertEqual(rows[4]["delta_baseline_reason"], "nonincreasing_state_time")
            self.assertEqual(rows[5]["delta_baseline_reason"], "joint_feedback_jump")
            self.assertIsNone(rows[5]["measured_dq_deg"])
            self.assertEqual(rows[5]["measured_dq_from_first_deg"], [-349.] * 6)
            self.assertEqual(rows[6]["measured_dq_deg"], [1.] * 6)

    def test_frame_waits_for_arriving_right_state_and_depth_is_lossless(self):
        import cv2

        with tempfile.TemporaryDirectory() as directory:
            writer = self.writer(directory)
            self.state(writer, 1_010_000_000, 0)
            image = np.array([[0, 1, 256], [4095, 32768, 65535]], np.uint16)
            frame = FakeFrame("depth", image, 7, 15.0, "hardware", time.monotonic_ns(),
                              1_020_000_000, metadata={"depth_scale_m": .001})
            writer.add_frame(frame)
            self.assertEqual(read_rows(writer.path / "frames.jsonl"), [])
            self.state(writer, 1_030_000_000, 2)
            rows = read_rows(writer.path / "frames.jsonl")
            pair = rows[0]["pairing"]
            self.assertEqual(pair["status"], "interpolated_PC_timestamp_estimate")
            self.assertEqual(pair["state_indices"], [0, 1])
            self.assertEqual(pair["joint_deg_estimate"], [1.] * 6)
            restored = cv2.imread(str(writer.path / rows[0]["file"]), cv2.IMREAD_UNCHANGED)
            np.testing.assert_array_equal(restored, image)
            self.assertEqual(restored.dtype, np.uint16)
            self.assertFalse(rows[0]["hardware_synchronized"])

    def test_missing_pair_is_explicit_and_not_fabricated(self):
        with tempfile.TemporaryDirectory() as directory:
            writer = self.writer(directory, "rgb")
            writer.add_frame(FakeFrame("rgb", np.zeros((2, 3, 3), np.uint8), 1, 0., "hardware",
                                      time.monotonic_ns(), 1_020_000_000, metadata={}))
            summary = writer.finish("operator_stop")
            pair = read_rows(writer.path / "frames.jsonl")[0]["pairing"]
            self.assertEqual(pair["status"], "unpaired")
            self.assertNotIn("joint_deg_estimate", pair)
            self.assertFalse(summary["demonstration_valid"])
            self.assertEqual(summary["result"], "incomplete")

    def test_nearest_is_labelled_estimated_and_bounded(self):
        with tempfile.TemporaryDirectory() as directory:
            writer = self.writer(directory, "rgb")
            self.state(writer, 1_010_000_000, 4)
            pair = writer._pair(1_020_000_000, final=True)
            self.assertEqual(pair["status"], "nearest_estimated")
            self.assertEqual(pair["offset_ms"], -10.)
            self.assertEqual(writer._pair(1_500_000_000, final=True)["status"], "unpaired")

    def test_all_modes_retain_states_and_separate_stream_times(self):
        for mode in ("rgbd", "rgb", "depth"):
            with self.subTest(mode=mode), tempfile.TemporaryDirectory() as directory:
                writer = self.writer(directory, mode)
                self.state(writer, 1_010_000_000, 4)
                for index, stream in enumerate(writer.selected):
                    image = np.zeros((2, 3, 3), np.uint8) if stream == "rgb" else np.zeros((2, 3), np.uint16)
                    writer.add_frame(FakeFrame(stream, image, 1, index + 1., "hardware", time.monotonic_ns(),
                                              1_010_000_000 + index, metadata={}))
                self.state(writer, 1_030_000_000, 5)
                summary = writer.finish("operator_stop")
                self.assertEqual(summary["result"], "completed")
                self.assertEqual(len(read_rows(writer.path / "states.jsonl")), 2)
                rows = read_rows(writer.path / "frames.jsonl")
                self.assertEqual([r["timestamp_ns"] for r in rows], [1_010_000_000 + i for i in range(len(rows))])
                self.assertTrue(json.loads((writer.path / "episode.json").read_text())["finished"])

    def test_absent_raw_device_timestamp_uses_explicit_pc_estimate(self):
        with tempfile.TemporaryDirectory() as directory:
            writer = self.writer(directory, "rgb")
            self.state(writer, 1_010_000_000, 4)
            writer.add_frame(FakeFrame("rgb", np.zeros((2, 3, 3), np.uint8), 1, None,
                                      "unknown", time.monotonic_ns(), 1_010_000_000,
                                      timestamp_source="pc_received_fallback", metadata={"timestamp_uncertain": True}))
            row = read_rows(writer.path / "frames.jsonl")[0]
            self.assertIsNone(row["device_timestamp_ms"])
            self.assertEqual(row["timestamp_source"], "pc_received_fallback")
            self.assertTrue(row["metadata"]["timestamp_uncertain"])

    def test_frame_number_gap_is_unattributed_diagnostic(self):
        with tempfile.TemporaryDirectory() as directory:
            writer = self.writer(directory, "rgb")
            self.state(writer, 1_010_000_000, 4)
            for number, stamp in ((8, 1_010_000_000), (12, 1_020_000_000)):
                writer.add_frame(FakeFrame("rgb", np.zeros((2, 3, 3), np.uint8), number, 10.,
                                          "hardware", time.monotonic_ns(), stamp, metadata={}))
            writer.flush_pending(final=True)
            rows = read_rows(writer.path / "frames.jsonl")
            self.assertEqual(rows[1]["frame_number_gap"], 3)
            self.assertEqual(rows[1]["frame_gap_attribution"], "camera_or_transport_or_worker_unspecified")
            self.assertEqual(writer.counts["skipped_frame_numbers"], 3)
            events = read_rows(writer.path / "events.jsonl")
            self.assertTrue(any(e["event"] == "camera_frame_number_gap" for e in events))

    def test_pending_earlier_frame_blocks_later_pairable_frame_until_resolved(self):
        with tempfile.TemporaryDirectory() as directory:
            writer = self.writer(directory)
            self.state(writer, 1_010_000_000, 0)
            writer.add_frame(FakeFrame("rgb", np.zeros((2, 3, 3), np.uint8), 1, 20., "hardware",
                                      time.monotonic_ns(), 1_020_000_000, metadata={}))
            writer.add_frame(FakeFrame("depth", np.zeros((2, 3), np.uint16), 1, 10., "hardware",
                                      time.monotonic_ns(), 1_010_000_000, metadata={}))
            self.assertEqual(read_rows(writer.path / "frames.jsonl"), [])
            self.state(writer, 1_030_000_000, 2)
            rows = read_rows(writer.path / "frames.jsonl")
            self.assertEqual([row["frame_index"] for row in rows], [0, 1])
            self.assertEqual([row["timestamp_ns"] for row in rows], [1_020_000_000, 1_010_000_000])

    def test_expired_pending_head_is_forced_before_pairable_successor(self):
        with tempfile.TemporaryDirectory() as directory:
            writer = self.writer(directory)
            self.state(writer, 1_010_000_000, 0)
            writer.add_frame(FakeFrame("rgb", np.zeros((2, 3, 3), np.uint8), 1, 20., "hardware",
                                      time.monotonic_ns(), 1_020_000_000, metadata={}))
            writer.add_frame(FakeFrame("depth", np.zeros((2, 3), np.uint16), 1, 10., "hardware",
                                      time.monotonic_ns(), 1_010_000_000, metadata={}))
            row, _ = writer.pending[0]
            writer.pending[0] = (row, time.monotonic_ns() - 101_000_000)
            writer.flush_pending()
            rows = read_rows(writer.path / "frames.jsonl")
            self.assertEqual([row["frame_index"] for row in rows], [0, 1])
            self.assertEqual(rows[0]["pairing"]["status"], "nearest_estimated")


class WorkerTests(unittest.TestCase):
    def setUp(self):
        self.directory = tempfile.TemporaryDirectory()
        self.addCleanup(self.directory.cleanup)
        self.recorders = []
        self.addCleanup(self.close_all)

    def close_all(self):
        for recorder in self.recorders:
            recorder.close()

    def recorder(self, **options):
        # Existing acquisition fixtures deliberately exercise both streams.
        # Production's implicit default is checked separately below.
        options.setdefault("mode", "rgbd")
        recorder = EpisodeRecorder(options, self.directory.name, {"synthetic": True}, camera_factory=FakeCapture)
        self.recorders.append(recorder)
        return recorder

    def until(self, recorder, predicate, timeout=4, *, feed=False):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if feed:
                now = time.monotonic_ns()
                recorder.observe(dict(state_timestamp_ns=now, joint_deg=[.1] * 6,
                                      actual_pose={}, xr={}, gripper={}, command_joint_deg=None))
            status = recorder.status
            if predicate(status):
                return status
            time.sleep(.005)
        self.fail(f"Worker condition timed out: {recorder.status}")

    def left(self, recorder, stamp, **values):
        now = time.monotonic_ns()
        controls = dict(timestamp_ns=stamp, pc_read_ns=now, stream_timestamp_ns=stamp,
                        stream_pc_read_ns=now, valid=True, grip=0, trigger=0, x=False, y=False)
        controls.update(values)
        recorder.observe(dict(state_timestamp_ns=now, joint_deg=[.1] * 6), controls)
        return recorder.status

    def connect_left(self, recorder, *, first=1000):
        self.left(recorder, first)
        self.left(recorder, first + 1000)
        self.left(recorder, first + 2000)
        self.assertTrue(recorder.status["input_ready"])

    def trigger_to_start(self, recorder, *, first=10000):
        status = self.left(recorder, first, trigger=1)
        self.assertEqual(status["state"], "STARTING")
        return self.left(recorder, first + 1000)

    def test_implicit_default_rgb_and_programmatic_explicit_mode_before_vr(self):
        recorder = EpisodeRecorder({}, self.directory.name, {}, camera_factory=FakeCapture)
        self.recorders.append(recorder)
        self.assertEqual(recorder.status["mode"], "rgb")
        self.assertFalse(recorder.status["xr_stream_online"])
        explicit = self.recorder(mode="depth")
        self.assertEqual(explicit.status["mode"], "depth")
        self.assertTrue(explicit.request_start())
        self.until(explicit, lambda s: s["state"] == "RECORDING")
        metadata = json.loads((Path(explicit.status["path"]) / "episode.json").read_text())
        self.assertEqual(metadata["mode"], "depth")
        self.assertIsNone(metadata["xr_connection_generation"])

    def test_two_named_cameras_write_independent_frames_with_shared_joint_states(self):
        options = load_config(DEFAULT_TEMPLATE)["recording"]["episodes"]
        self.assertEqual((options["mode"], options["camera"]["fps"]), ("rgbd", 30))
        cameras = {"cam1": "001", "cam2": "002"}
        recorder = self.recorder(**dict(options, cameras=cameras, prewarm_s=.1))
        recorder.prewarm_camera()
        self.until(recorder, lambda status: status["camera_state"] == "READY")
        self.connect_left(recorder)
        self.assertEqual(recorder.status["mode"], "rgbd")
        self.assertTrue(recorder.request_start())
        status = self.until(recorder, lambda s: all(s["counts"].get(k, 0) >= 12 for k in ("rgb", "depth")), feed=True)
        episode = Path(status["path"])
        recorder.request_stop()
        self.until(recorder, lambda status: status["state"] == "IDLE")
        manifest = json.loads((episode / "episode.json").read_text())
        self.assertEqual({key: value["device"]["serial"] for key, value in manifest["cameras"].items()}, cameras)
        frames = read_rows(episode / "frames.jsonl")
        states = read_rows(episode / "states.jsonl")
        folders = set()
        for key in manifest["camera_stream_counts"]:
            camera_id, stream = key.split("/")
            folder = f"{stream}_{camera_id}"
            folders.add(folder)
            view = [frame for frame in frames if frame["camera_id"] == camera_id and frame["stream"] == stream]
            self.assertGreaterEqual(len(view), 5)
            self.assertEqual([frame["stream_index"] for frame in view], list(range(len(view))))
            self.assertTrue(all(frame["file"].startswith(f"{folder}/") and
                                (episode / frame["file"]).is_file() for frame in view))
            paired = [frame for frame in view if frame["pairing"]["status"] == "interpolated_PC_timestamp_estimate"]
            self.assertTrue(paired)
            for frame in paired:
                left, right = [states[i]["state_timestamp_ns"] for i in frame["pairing"]["state_indices"]]
                self.assertLessEqual(left, frame["timestamp_ns"])
                self.assertGreaterEqual(right, frame["timestamp_ns"])
        expected_folders = {"rgb_cam1", "rgb_cam2", "depth_cam1", "depth_cam2"}
        self.assertEqual(folders, expected_folders)
        self.assertEqual({path.name for path in episode.iterdir() if path.is_dir()}, expected_folders)

    def test_initial_connection_keeps_rgbd_default_and_x_cycles_from_rgbd(self):
        recorder = self.recorder(mode="rgbd")
        self.left(recorder, 1000)
        status = self.left(recorder, 2000, grip=1, x=1)
        self.assertEqual(status["mode"], "rgbd")
        self.assertEqual(status["state"], "IDLE")
        self.assertFalse(status["input_ready"])
        self.assertEqual(status["xr_connection_generation"], 1)
        self.left(recorder, 3000, grip=1, x=1)
        self.assertEqual(recorder.status["mode"], "rgbd")
        for stamp, expected in ((5000, "rgb"), (7000, "depth"), (9000, "rgbd")):
            self.left(recorder, stamp - 1000)
            status = self.left(recorder, stamp, x=1)
            self.assertEqual(status["mode"], expected)
            self.assertEqual(status["state"], "IDLE")
        self.assertEqual(recorder.status["xr_connection_generation"], 1)

    def test_short_invalid_and_single_reordered_timestamp_do_not_reset_mode(self):
        recorder = self.recorder(mode="rgb")
        self.connect_left(recorder)
        self.left(recorder, 4000, x=1)
        self.assertEqual(recorder.status["mode"], "depth")
        self.left(recorder, 5000, valid=False, grip=float("nan"))
        self.left(recorder, 1000)
        self.assertEqual(recorder.status["mode"], "depth")
        self.left(recorder, 6000)
        self.left(recorder, 6000)
        self.assertEqual(recorder.status["mode"], "depth")
        self.assertEqual(recorder.status["xr_connection_generation"], 1)
        self.assertTrue(recorder.status["xr_stream_online"])

    def test_continuous_timestamp_recovery_resets_once_and_requires_new_release(self):
        recorder = self.recorder()
        self.connect_left(recorder)
        self.left(recorder, 4000, x=1)
        recorder.xr_stream.last_progress_ns = time.monotonic_ns() - 1_000_000_001
        recorder.observe(None)
        self.assertFalse(recorder.status["xr_stream_online"])
        self.assertEqual(recorder.status["mode"], "rgb")
        status = self.left(recorder, 5000, x=1, grip=1)
        self.assertEqual((status["xr_connection_generation"], status["mode"]), (2, "rgbd"))
        self.assertFalse(status["input_ready"])
        self.left(recorder, 6000, x=1, grip=1)
        self.assertEqual(recorder.status["state"], "IDLE")
        self.left(recorder, 7000)
        self.left(recorder, 8000, x=1)
        self.assertEqual(recorder.status["mode"], "rgb")
        self.left(recorder, 9000)
        self.assertEqual(recorder.status["mode"], "rgb", "same connection must not reset again")

    def test_two_low_epoch_samples_reset_once_but_one_low_sample_does_not(self):
        recorder = self.recorder(mode="rgb")
        self.connect_left(recorder)
        self.left(recorder, 4000, x=1)
        self.left(recorder, 100)
        self.assertEqual((recorder.status["xr_connection_generation"], recorder.status["mode"]), (1, "depth"))
        self.left(recorder, 200, x=1)
        self.assertEqual((recorder.status["xr_connection_generation"], recorder.status["mode"]), (2, "rgb"))
        self.assertFalse(recorder.status["input_ready"])
        self.left(recorder, 300, x=1)
        self.assertEqual(recorder.status["mode"], "rgb")

    def test_disconnect_saves_old_generation_incomplete_and_defers_reset_while_saving(self):
        recorder = self.recorder(camera={"close_delay_s": .15})
        self.connect_left(recorder)
        self.left(recorder, 4000, x=1)
        self.left(recorder, 5000)
        recorder.request_start()
        self.until(recorder, lambda s: s["state"] == "RECORDING")
        self.until(recorder, lambda s: s["counts"].get("states", 0) >= 3, feed=True)
        old_path = Path(recorder.status["path"])
        recorder.xr_stream.last_progress_ns = time.monotonic_ns() - 1_000_000_001
        recorder.observe(dict(state_timestamp_ns=time.monotonic_ns(), joint_deg=[99] * 6))
        self.assertEqual(recorder.status["state"], "SAVING")
        status = self.left(recorder, 6000, grip=1, x=1)
        self.assertEqual(status["state"], "SAVING")
        self.assertEqual(status["mode"], "rgb")
        self.assertTrue(status["pending_mode_reset"])
        status = self.until(recorder, lambda s: s["state"] == "IDLE")
        self.assertEqual(status["mode"], "rgbd")
        self.assertFalse(status["pending_mode_reset"])
        self.assertFalse(status["input_ready"])
        self.assertEqual(status["last_result"], "incomplete")
        self.assertEqual(status["episode_results"]["incomplete"], 1)
        self.assertTrue(status["recording_failed_ever"])
        metadata = json.loads((old_path / "episode.json").read_text())
        self.assertEqual(metadata["mode"], "rgb")
        self.assertEqual(metadata["xr_connection_generation"], 1)
        self.assertEqual(metadata["end_reason"], "xr_connection_lost")
        self.assertTrue(metadata["interrupted"])
        self.assertFalse(metadata["data_complete"])
        self.assertTrue(all(row["xr_connection_generation"] == 1 for row in read_rows(old_path / "frames.jsonl")))
        states = read_rows(old_path / "states.jsonl")
        self.assertTrue(all(row["xr_connection_generation"] == 1 and row["joint_deg"] != [99] * 6 for row in states))
        self.left(recorder, 7000, grip=1, x=1)
        self.assertEqual(recorder.status["state"], "IDLE")
        self.left(recorder, 8000)
        self.left(recorder, 9000, x=1)
        self.assertEqual(recorder.status["mode"], "rgb")

    def test_epoch_change_during_start_cancels_before_ready_and_preserves_old_mode(self):
        recorder = self.recorder(mode="rgb", camera={"start_delay_s": .2})
        self.connect_left(recorder)
        self.left(recorder, 4000, x=1)
        self.left(recorder, 5000)
        recorder.request_start()
        self.left(recorder, 100)
        status = self.left(recorder, 200, grip=1, x=1)
        self.assertEqual(status["state"], "SAVING")
        self.assertEqual(status["mode"], "depth")
        self.assertTrue(status["pending_mode_reset"])
        status = self.until(recorder, lambda s: s["state"] == "IDLE")
        self.assertEqual(status["mode"], "rgb")
        metadata = json.loads((Path(status["path"]) / "episode.json").read_text())
        self.assertEqual(metadata["end_reason"], "xr_epoch_changed")
        self.assertEqual(metadata["xr_connection_generation"], 1)
        self.assertEqual(metadata["mode"], "depth")
        self.assertIsNone(metadata["actual_start_ns"])
        self.assertEqual(metadata["result"], "incomplete")

    def test_normal_left_stop_preserves_selection_for_next_episode_same_connection(self):
        recorder = self.recorder(mode="rgb")
        self.connect_left(recorder)
        self.left(recorder, 4000, x=1)
        self.left(recorder, 5000)
        recorder.request_start()
        self.until(recorder, lambda s: s["state"] == "RECORDING")
        self.until(recorder, lambda s: s["counts"].get("states", 0) >= 3, feed=True)
        self.left(recorder, 6000, trigger=1)
        status = self.until(recorder, lambda s: s["state"] == "IDLE")
        self.assertEqual(status["mode"], "depth")
        self.assertEqual(status["last_result"], "completed")
        self.assertEqual(status["xr_connection_generation"], 1)
        self.left(recorder, 7000)
        old_path = status["path"]
        self.trigger_to_start(recorder, first=8000)
        self.until(recorder, lambda s: s["state"] == "RECORDING")
        metadata = json.loads((Path(recorder.status["path"]) / "episode.json").read_text())
        self.assertEqual(metadata["mode"], "depth")
        self.assertEqual(metadata["xr_connection_generation"], 1)
        self.assertNotEqual(recorder.status["path"], old_path)

    def test_left_grip_keeps_camera_idle_until_a_trigger_press(self):
        recorder = self.recorder()
        self.connect_left(recorder)
        stamp = 4000
        for _ in range(6):
            status = self.left(recorder, stamp, grip=1)
            self.assertEqual(status["state"], "IDLE")
            stamp += 1000
            time.sleep(.02)
        status = self.left(recorder, stamp)
        self.assertEqual(status["state"], "IDLE")
        self.assertIsNone(status["path"])
        self.assertEqual(list(Path(self.directory.name).iterdir()), [])
        self.trigger_to_start(recorder, first=stamp+1000)
        self.until(recorder, lambda s: s["state"] == "RECORDING")
        self.assertIsNotNone(recorder.status["path"])

    def test_held_start_trigger_keeps_recording_across_worker_ready(self):
        recorder = self.recorder(camera={"start_delay_s": .1})
        self.connect_left(recorder)
        stamp = 4000
        self.assertEqual(self.left(recorder, stamp, trigger=1)["state"], "STARTING")
        deadline = time.monotonic() + .4
        while time.monotonic() < deadline:
            stamp += 1000
            status = self.left(recorder, stamp, trigger=1)
            self.assertIn(status["state"], ("STARTING", "RECORDING"))
            time.sleep(.02)
        self.assertEqual(status["state"], "RECORDING")
        self.left(recorder, stamp + 1000)
        self.assertEqual(self.left(recorder, stamp + 2000, trigger=1)["state"], "SAVING")
        status = self.until(recorder, lambda s: s["state"] == "IDLE")
        self.assertEqual(status["last_result"], "completed")

    def test_second_trigger_press_cancels_pending_camera_startup(self):
        recorder = self.recorder(camera={"start_delay_s": .3})
        self.connect_left(recorder)
        self.left(recorder, 4000, trigger=1)
        self.left(recorder, 5000)
        self.assertEqual(self.left(recorder, 6000, trigger=1)["state"], "SAVING")
        status = self.until(recorder, lambda s: s["state"] == "IDLE")
        metadata = json.loads((Path(status["path"]) / "episode.json").read_text())
        self.assertIsNone(metadata["actual_start_ns"])
        self.assertEqual(metadata["result"], "incomplete")

    def test_session_exit_latch_keeps_camera_and_tail_states_until_explicit_finalize(self):
        recorder = self.recorder(stop_session_on_trigger=True)
        self.connect_left(recorder)
        self.trigger_to_start(recorder, first=4000)
        self.until(recorder, lambda s: s['state'] == 'RECORDING')
        status = self.left(recorder, 6000, trigger=1)
        self.assertTrue(status['session_stop_requested'])
        self.assertEqual(status['state'], 'RECORDING')
        # No XR polling while the owner confirms its arm stop. This must not
        # trigger the ordinary XR-disconnect camera cutoff during shutdown.
        recorder.xr_stream.last_progress_ns = time.monotonic_ns() - 2_000_000_000
        self.until(recorder, lambda s: s['counts'].get('states', 0) >= 8, feed=True)
        self.assertEqual(recorder.status['state'], 'RECORDING')
        recorder.request_stop(timestamp_ns=time.monotonic_ns())
        status = self.until(recorder, lambda s: s['state'] == 'IDLE')
        self.assertFalse(recorder.request_start())
        metadata = json.loads((Path(status['path'])/'episode.json').read_text())
        self.assertEqual(metadata['result'], 'completed')
        self.assertGreater(metadata['counts']['states'], 0)

    def test_press_during_save_is_not_replayed_into_next_episode(self):
        recorder = self.recorder(camera={"close_delay_s": .2})
        self.connect_left(recorder)
        self.trigger_to_start(recorder, first=4000)
        self.until(recorder, lambda s: s["state"] == "RECORDING")
        self.until(recorder, lambda s: s["counts"].get("states", 0) >= 3, feed=True)
        old_path = recorder.status["path"]
        self.assertEqual(self.left(recorder, 6000, trigger=1)["state"], "SAVING")
        self.left(recorder, 7000)
        self.left(recorder, 8000, trigger=1)
        self.until(recorder, lambda s: s["state"] == "IDLE")
        status = self.left(recorder, 9000, trigger=1)
        self.assertEqual(status["state"], "IDLE")
        self.assertEqual(status["path"], old_path)
        self.left(recorder, 10000)
        self.assertEqual(self.left(recorder, 11000, trigger=1)["state"], "STARTING")
        self.assertNotEqual(recorder.status["path"], old_path)

    def test_reconnect_during_already_requested_normal_save_keeps_original_result(self):
        recorder = self.recorder(mode="rgb", camera={"close_delay_s": .15})
        self.connect_left(recorder)
        self.left(recorder, 4000, x=1)
        self.left(recorder, 5000)
        recorder.request_start()
        self.until(recorder, lambda s: s["state"] == "RECORDING")
        self.until(recorder, lambda s: s["counts"].get("states", 0) >= 3, feed=True)
        old_path = Path(recorder.status["path"])
        recorder.request_stop()
        recorder.xr_stream.last_progress_ns = time.monotonic_ns() - 1_000_000_001
        status = self.left(recorder, 6000, grip=1, x=1)
        self.assertEqual(status["state"], "SAVING")
        self.assertEqual(status["mode"], "depth")
        self.assertTrue(status["pending_mode_reset"])
        status = self.until(recorder, lambda s: s["state"] == "IDLE")
        self.assertEqual(status["mode"], "rgb")
        self.assertEqual(status["last_result"], "completed")
        self.assertFalse(status["recording_failed_ever"])
        metadata = json.loads((old_path / "episode.json").read_text())
        self.assertEqual(metadata["result"], "completed")
        self.assertEqual(metadata["end_reason"], "left_trigger_or_operator_stop")
        self.assertFalse(metadata["interrupted"])

    def test_spawn_mode_selection_ready_boundary_and_files(self):
        recorder = self.recorder(mode="rgb")
        self.assertTrue(recorder.cycle_mode())
        self.assertEqual(recorder.status["mode"], "depth")
        self.assertTrue(recorder.request_start())
        self.assertFalse(recorder.cycle_mode())
        self.until(recorder, lambda s: s["state"] == "RECORDING")
        self.assertNotEqual(recorder.process.pid, os.getpid())
        recorder.observe(dict(state_timestamp_ns=1, joint_deg=[99] * 6))
        self.until(recorder, lambda s: s["counts"].get("states", 0) >= 5, feed=True)
        self.assertTrue(recorder.request_stop())
        status = self.until(recorder, lambda s: s["state"] == "IDLE")
        path = Path(status["path"])
        metadata = json.loads((path / "episode.json").read_text())
        self.assertEqual(metadata["camera"]["mode"], "depth")
        self.assertGreater(metadata["actual_start_ns"], metadata["requested_start_ns"])
        self.assertTrue(list((path / "depth").glob("*.png")))
        self.assertFalse((path / "rgb").exists())
        rows = read_rows(path / "states.jsonl")
        self.assertTrue(all(row["state_timestamp_ns"] >= metadata["actual_start_ns"] for row in rows))
        self.assertTrue(all(row["joint_deg"] != [99] * 6 for row in rows))
        self.assertEqual(status["last_result"], "completed")

    def test_stop_during_start_never_admits_a_recording_segment(self):
        recorder = self.recorder(camera={"start_delay_s": .15})
        self.assertTrue(recorder.request_start())
        self.assertTrue(recorder.request_stop())
        self.assertFalse(recorder.request_start())
        status = self.until(recorder, lambda s: s["state"] == "IDLE")
        metadata = json.loads((Path(status["path"]) / "episode.json").read_text())
        self.assertEqual(metadata["result"], "incomplete")
        self.assertIsNone(metadata["actual_start_ns"])
        self.assertEqual(metadata["counts"]["states"], 0)

    def test_overflow_is_nonblocking_explicit_and_cannot_complete(self):
        recorder = self.recorder(queue_size=1, camera={"read_delay_s": .15})
        recorder.request_start()
        self.until(recorder, lambda s: s["state"] == "RECORDING")
        started = time.monotonic()
        for _ in range(100):
            recorder.observe(dict(state_timestamp_ns=time.monotonic_ns(), joint_deg=[0] * 6))
        self.assertLess(time.monotonic() - started, .3)
        self.assertGreater(recorder.dropped.value, 0)
        self.assertTrue(recorder.request_stop(), "STOP must bypass the full telemetry queue")
        status = self.until(recorder, lambda s: s["state"] == "IDLE")
        self.assertEqual(status["last_result"], "incomplete")
        self.assertFalse(status["demonstration_valid"])
        metadata = json.loads((Path(status["path"]) / "episode.json").read_text())
        self.assertIn("state_queue_saturated", metadata["invalid_reasons"])
        self.assertGreater(metadata["counts"]["dropped_states"], 0)

    def test_camera_failure_is_visible_and_preserves_partial_data(self):
        recorder = self.recorder(camera={"fail_after": 8})
        recorder.request_start()
        self.until(recorder, lambda s: s["state"] == "RECORDING")
        status = self.until(recorder, lambda s: s["state"] == "IDLE", feed=True)
        self.assertEqual(status["last_result"], "failed")
        self.assertIn("synthetic camera failure", status["error"])
        path = Path(status["path"])
        self.assertTrue(list((path / "rgb").glob("*.jpg")))
        self.assertEqual(json.loads((path / "episode.json").read_text())["result"], "failed")

    def test_camera_close_failure_is_not_reported_as_success(self):
        recorder = self.recorder(camera={"close_error": True})
        recorder.request_start()
        self.until(recorder, lambda s: s["state"] == "RECORDING")
        self.until(recorder, lambda s: s["counts"].get("states", 0) >= 3, feed=True)
        recorder.request_stop()
        status = self.until(recorder, lambda s: s["state"] == "IDLE")
        self.assertEqual(status["last_result"], "failed")
        self.assertIn("close failure", status["error"])
        self.assertEqual(json.loads((Path(status["path"]) / "episode.json").read_text())["result"], "failed")

    def test_missing_one_selected_stream_fails_even_if_other_stream_continues(self):
        recorder = self.recorder(camera={"drop_depth_after": 3}, camera_stall_timeout_s=.12)
        recorder.request_start()
        self.until(recorder, lambda s: s["state"] == "RECORDING")
        status = self.until(recorder, lambda s: s["state"] == "IDLE", feed=True)
        self.assertEqual(status["last_result"], "failed")
        self.assertIn("depth", status["error"])
        self.assertEqual(status["episode_results"]["failed"], 1)
        self.assertTrue(status["recording_failed_ever"])
        self.assertIn("depth", status["last_error"])

    def test_ready_waits_for_both_selected_streams_and_discards_warmup(self):
        recorder = self.recorder(camera={"depth_delay_frames": 12})
        recorder.request_start()
        status = self.until(recorder, lambda s: s["state"] == "RECORDING")
        metadata = json.loads((Path(status["path"]) / "episode.json").read_text())
        self.assertGreaterEqual(metadata["warmup_frames_discarded"]["rgb"], 15)
        self.assertEqual(metadata["warmup_frames_discarded"]["depth"], 3)
        self.assertGreaterEqual(metadata["warmup_last_frames"]["rgb"]["consecutive_frames"], 3)
        self.assertEqual(metadata["warmup_last_frames"]["depth"]["consecutive_frames"], 3)
        self.assertGreater(metadata["warmup_last_frames"]["depth"]["pc_received_ns"], 0)
        self.assertEqual(metadata["counts"]["frames"], 0)
        self.assertGreater(metadata["actual_start_ns"] - metadata["requested_start_ns"], 120_000_000)
        recorder.request_stop()
        self.until(recorder, lambda s: s["state"] == "IDLE")

    def test_missing_stream_during_warmup_never_reports_ready(self):
        recorder = self.recorder(camera={"only_stream": "rgb"}, startup_timeout_s=.4)
        recorder.request_start()
        # The spawned worker already received the 0.4 s warmup deadline.
        # Give only the parent watchdog time to receive/finalize that failure;
        # this test targets missing depth, not OS scheduling of process teardown.
        recorder.options = dict(recorder.options, startup_timeout_s=3.)
        status = self.until(recorder, lambda s: s["state"] == "IDLE")
        self.assertEqual(status["last_result"], "failed")
        self.assertIn("depth", status["error"])
        metadata = json.loads((Path(status["path"]) / "episode.json").read_text())
        self.assertIsNone(metadata["actual_start_ns"])
        self.assertEqual(metadata["counts"]["frames"], 0)

    def test_failed_episode_remains_in_cumulative_summary_after_later_start(self):
        recorder = self.recorder(camera={"start_error": True})
        recorder.request_start()
        self.until(recorder, lambda s: s["state"] == "IDLE" and s.get("last_result") == "failed")
        recorder.stop_timestamp.value = 99
        self.assertTrue(recorder.request_start())
        self.assertEqual(recorder.stop_timestamp.value, 0)
        self.assertTrue(recorder.status["recording_failed_ever"])
        self.assertEqual(recorder.status["episode_results"]["failed"], 1)
        self.until(recorder, lambda s: s["state"] == "IDLE")
        self.assertEqual(recorder.status["episode_results"]["failed"], 2)

    def test_hung_camera_shutdown_is_bounded_and_manifest_stays_incomplete(self):
        marker = str(Path(self.directory.name) / "start-marker")
        recorder = self.recorder(camera={"start_delay_s": 30, "start_marker": marker}, close_timeout_s=.05)
        recorder.request_start()
        deadline = time.monotonic() + 4
        while not Path(marker).exists() and time.monotonic() < deadline:
            time.sleep(.01)
        self.assertTrue(Path(marker).exists())
        self.assertTrue((Path(recorder.status["path"]) / "episode.json").exists())
        started = time.monotonic()
        status = recorder.close()
        self.assertLess(time.monotonic() - started, .5)
        self.assertEqual(status["last_result"], "incomplete")
        self.assertEqual(status["error"], "episode_worker_shutdown_timeout")
        self.assertFalse(recorder.process.is_alive())
        metadata = json.loads((Path(status["path"]) / "episode.json").read_text())
        self.assertEqual(metadata["result"], "incomplete")
        self.assertFalse(metadata["finished"])
        self.assertFalse(metadata["data_complete"])
        self.assertEqual(recorder.close()["state"], "CLOSED")

    def test_encoder_write_failure_is_visible_and_keeps_earlier_files(self):
        recorder = self.recorder(camera={"write_failure_after": 8})
        recorder.request_start()
        self.until(recorder, lambda s: s["state"] == "RECORDING")
        status = self.until(recorder, lambda s: s["state"] == "IDLE", feed=True)
        self.assertEqual(status["last_result"], "failed")
        self.assertIn("Image encoding/write failed", status["error"])
        path = Path(status["path"])
        self.assertTrue(list((path / "rgb").glob("*.jpg")))
        metadata = json.loads((path / "episode.json").read_text())
        self.assertFalse(metadata["data_complete"])
        self.assertEqual(metadata["result"], "failed")


if __name__ == "__main__":
    unittest.main()
