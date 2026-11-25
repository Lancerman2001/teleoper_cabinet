from copy import deepcopy
import io
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import numpy as np

from teleop_toolkit.config import load_config, validate_config
from teleop_toolkit.episode_runtime import run_record_only
from teleop_toolkit.recording import SessionRecorder
from teleop_toolkit.runtime import snapshot_recording_timestamp
from teleop_toolkit.simulation import SimulatedRobot


class EpisodeIntegrationTests(unittest.TestCase):
    def test_read_only_recording_stop_returns_without_any_actuator_call(self):
        config = load_config()
        config['recording']['episodes'] = dict(enabled=True, stop_session_on_trigger=True)
        robot = SimulatedRobot(motion_enabled=False)
        cutoffs = []
        class Episodes:
            status = dict(state='RECORDING', mode='rgb', session_stop_requested=True)
            def __init__(self, *args):pass
            def observe(self, *args):pass
            def request_stop(self, **kwargs):cutoffs.append(kwargs)
            def close(self, **kwargs):pass
        source = SimpleNamespace(connect=lambda:None, read_left_controls=lambda:{'valid':False},
            read=lambda:None, close=lambda:None)
        module = SimpleNamespace(RealManBackend=lambda *args, **kwargs:robot, XrSource=lambda:source)
        with tempfile.TemporaryDirectory() as temporary:
            config['recording']['root'] = temporary
            with patch.dict('sys.modules', {'teleop_toolkit.hardware':module,
                'teleop_toolkit.episode_recording':SimpleNamespace(EpisodeRecorder=Episodes)}), \
                 patch('sys.stdout', new_callable=io.StringIO):
                result = run_record_only(config, seconds=1.)
        self.assertEqual(result['result'], 'recording_stop')
        self.assertEqual(len(cutoffs), 1)
        self.assertEqual(robot.arm_tx+robot.gripper_tx+robot.stop_count, 0)

    def test_recording_time_uses_joint_query_not_slow_peripheral_interval(self):
        snapshot = SimpleNamespace(read_started_ns=100, read_finished_ns=900,
                                   joint_read_started_ns=100, joint_read_finished_ns=120)
        self.assertEqual(snapshot_recording_timestamp(snapshot), 110)
        snapshot.joint_read_started_ns = snapshot.joint_read_finished_ns = None
        self.assertEqual(snapshot_recording_timestamp(snapshot), 500)

    def test_legacy_profiles_do_not_construct_episode_worker(self):
        module = SimpleNamespace(EpisodeRecorder=lambda *a, **k: self.fail("unexpected episode worker"))
        with tempfile.TemporaryDirectory() as root, patch.dict("sys.modules", {"teleop_toolkit.episode_recording": module}):
            recorder = SessionRecorder(root, {})
            recorder.state({"pc_monotonic_ns": 1})
            recorder.close(result="completed")
            self.assertIsNone(recorder.episode_status)

    def test_invalid_mode_and_double_camera_ownership_are_rejected(self):
        config = load_config()
        config["recording"]["episodes"] = {"enabled": True, "mode": "unknown"}
        with self.assertRaisesRegex(ValueError, "rgb/depth/rgbd"):
            validate_config(config)
        config["recording"]["episodes"]["mode"] = "depth"
        config["recording"]["camera"]["enabled"] = True
        with self.assertRaisesRegex(ValueError, "OpenCV"):
            validate_config(config)

    def test_recording_configuration_rejects_invalid_task_folders(self):
        config = load_config()
        config["recording"]["episodes"] = {"enabled": True}
        config["recording"]["task_name"] = "抓取杯子"
        validate_config(config)
        for value in ("", "..", "../other", "/tmp/task", "a/b", "a\\b", True, None, 1000):
            config["recording"]["task_name"] = value
            with self.subTest(value=value), self.assertRaisesRegex(ValueError, "task_name"):
                validate_config(config)

    def test_read_only_entry_records_joints_and_left_keys_without_right_pose_or_actuators(self):
        config = load_config()
        config["recording"]["episodes"] = {"enabled": True, "mode": "rgbd"}
        robot = SimulatedRobot(motion_enabled=False)
        rows, closed, constructors = [], [], []

        class LeftOnlySource:
            def connect(self):
                pass
            def read_left_controls(self):
                return {"valid": True, "timestamp_ns": 42, "pc_read_ns": 42,
                        "grip": 0, "trigger": 0, "x": False, "y": False}
            def read(self):
                raise RuntimeError("right pose getter unavailable")
            def close(self):
                closed.append("xr")

        class FakeEpisodes:
            status = {"state": "IDLE", "mode": "rgbd", "inputs_ready": False}
            def __init__(self, *args):
                constructors.append(args)
            def observe(self, row, left):
                rows.append(deepcopy(row))
            def close(self, **kwargs):
                closed.append("episodes")

        hardware = SimpleNamespace(InputUnavailable=ValueError, XrSource=LeftOnlySource,
            RealManBackend=lambda config, motion_enabled, **kwargs: robot if not motion_enabled else self.fail("motion enabled"))
        episodes = SimpleNamespace(EpisodeRecorder=FakeEpisodes)
        with tempfile.TemporaryDirectory() as root:
            config["recording"]["root"] = root
            with patch.dict("sys.modules", {"teleop_toolkit.hardware": hardware,
                    "teleop_toolkit.episode_recording": episodes}), patch("sys.stdout", new_callable=io.StringIO):
                result = run_record_only(config, seconds=0.05)
        self.assertGreater(len(rows), 0)
        self.assertEqual(len(rows[0]["joint_deg"]), 6)
        self.assertIsNone(rows[0]["xr"])
        self.assertTrue(rows[0]["left_controls"]["valid"])
        self.assertEqual(result["arm_tx"] + result["gripper_tx"] + result["stop_tx"], 0)
        self.assertEqual(robot.arm_tx + robot.gripper_tx + robot.stop_count, 0)
        self.assertTrue(robot.closed)
        self.assertEqual(set(closed), {"xr", "episodes"})
        self.assertEqual(len(constructors), 1)

    def test_cancel_during_robot_connect_returns_cleanly_without_recorder(self):
        config = load_config()
        config["recording"]["episodes"] = {"enabled": True}
        robot = SimulatedRobot(motion_enabled=False)
        def cancel():
            raise KeyboardInterrupt()
        robot.connect = cancel
        source = SimpleNamespace(close=lambda: None)
        module = SimpleNamespace(RealManBackend=lambda *a, **k: robot, XrSource=lambda: source)
        with patch.dict("sys.modules", {"teleop_toolkit.hardware": module}):
            result = run_record_only(config, seconds=0.05)
        self.assertIsNone(result["session"])
        self.assertEqual(result["result"], "operator_stop")
        self.assertTrue(robot.closed)

    def test_episode_worker_fault_remains_a_visible_recording_fault(self):
        class FailedEpisodes:
            status = {"state": "ERROR", "mode": "rgb", "error": "disk full"}
            def __init__(self, *args):
                pass
            def observe(self, *args):
                raise OSError("disk full")
            def close(self, **kwargs):
                pass
        module = SimpleNamespace(EpisodeRecorder=FailedEpisodes)
        with tempfile.TemporaryDirectory() as root, patch.dict("sys.modules", {"teleop_toolkit.episode_recording": module}):
            recorder = SessionRecorder(root, {}, episode_config={"enabled": True})
            recorder.state({"pc_monotonic_ns": 1, "joint_deg": np.zeros(6)})
            self.assertIn("disk full", recorder.episode_status["error"])
            self.assertIsNone(recorder.camera_error)
            recorder.close(result="completed")
            self.assertIn("disk full", recorder.metadata["episode_error"])
            self.assertTrue(recorder.metadata["episode_recording_failed"])

    def test_record_only_reports_failure_if_worker_fails_only_during_close(self):
        config = load_config()
        config["recording"]["episodes"] = {"enabled": True}
        robot = SimulatedRobot(motion_enabled=False)
        class Source:
            def connect(self):
                pass
            def read_left_controls(self):
                return {"valid": False}
            def read(self):
                raise ValueError("no right tracking")
            def close(self):
                pass
        class Episodes:
            status = {"state": "IDLE", "mode": "rgbd"}
            def __init__(self, *args):
                pass
            def observe(self, *args):
                pass
            def close(self, **kwargs):
                self.status = {"state": "CLOSED", "error": "disk flush failed", "recording_failed_ever": True}
        hardware = SimpleNamespace(RealManBackend=lambda *a, **k: robot, XrSource=Source)
        with tempfile.TemporaryDirectory() as root:
            config["recording"]["root"] = root
            with patch.dict("sys.modules", {"teleop_toolkit.hardware": hardware,
                    "teleop_toolkit.episode_recording": SimpleNamespace(EpisodeRecorder=Episodes)}), \
                    patch("sys.stdout", new_callable=io.StringIO):
                with self.assertRaisesRegex(RuntimeError, "未完整完成"):
                    run_record_only(config, seconds=0.01)
            from pathlib import Path
            import json
            metadata = json.loads(next(Path(root).glob("*/session.json")).read_text())
            self.assertEqual(metadata["result"], "recording_fault")
            self.assertEqual(metadata["recording_result"], "failed_or_incomplete")
        self.assertEqual(robot.arm_tx + robot.gripper_tx + robot.stop_count, 0)


if __name__ == "__main__":
    unittest.main()
