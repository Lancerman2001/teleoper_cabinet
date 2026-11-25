"""Real control/stop/recording flow with refreshed input and fake devices."""
import io
import json
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import MagicMock, patch

import numpy as np

from teleop_toolkit import hardware
from published_profile import simulated_full_profile
from teleop_toolkit.config import load_config
from teleop_toolkit.recording import SessionRecorder
from teleop_toolkit.recording_paths import task_root
from teleop_toolkit.runtime import run_live
from test_full_function_limits import FullLoopRobot, VirtualClock

ADAPTER = hardware.XrSource


class Source:
    def __init__(self, clock, *, release_at=None, loss_at=None, fine=False,
                 release_during_at=None, short_y=False):
        self.clock, self.release_at, self.loss_at = clock, release_at, loss_at
        self.fine, self.i, self.refresh_count = fine, 0, 0
        self.closed = False
        self.release_during_at, self.short_y = release_during_at, short_y
        self.motion_reads = 0

    def connect(self):
        pass

    def read(self):
        self.i += 1
        self.motion_reads = 0
        return self.frame()

    def frame(self, refreshed=False):
        held = self.i >= 5 and (self.release_at is None or self.i < self.release_at)
        if (self.release_during_at is not None and (self.i > self.release_during_at
                or refreshed and self.i == self.release_during_at)):
            held = False
        offset = max(0, self.i - 5) * .0001 + (.00005 if refreshed and held else 0.)
        return hardware.XRFrame(self.i * 20_000_000 + (8_000_000 if refreshed else 0),
            np.r_[[.2 + offset, .5, -.3], 0., 0., 0., 1.], float(held),
            float(self.i == 3 and not self.fine), right_a=self.i == 9)

    def refresh(self, frame, *, grip_threshold):
        self.refresh_count += 1
        if self.loss_at is not None and self.i >= self.loss_at:
            raise hardware.InputUnavailable('synthetic refresh tracking loss')
        latest = self.frame(refreshed=True)
        with patch.object(ADAPTER, 'read', return_value=latest):
            return ADAPTER().refresh(frame, grip_threshold=grip_threshold)

    def read_motion_controls(self):
        self.motion_reads += 1
        return dict(valid=True, timestamp_ns=self.i * 20_000_000,
            pc_read_ns=self.clock.monotonic_ns(),
            right_axis=(0., .4 if self.fine and self.i >= 5 else 0.),
            left_axis=(0., 0.), left_y=self.fine and self.i == 3
                and (not self.short_y or self.motion_reads == 1))

    def read_left_controls(self):
        return dict(valid=True, timestamp_ns=self.i * 20_000_000,
            pc_read_ns=self.clock.monotonic_ns(), x=False, y=False, grip=0., trigger=0.)

    def close(self):
        self.closed = True


class SlowFeedbackRobot(FullLoopRobot):
    def read(self, now_ns=None):
        self.clock.sleep(getattr(self, 'read_delay', .008))
        return super().read(now_ns)


class FollowRuntimeTests(unittest.TestCase):
    def exercise(self, *, release_at=None, loss_at=None, fine=False, recording_fault=False,
                 release_during_at=None, short_y=False, read_delay=.008):
        config = simulated_full_profile(legacy_rates=True)
        clock = VirtualClock()
        robot = SlowFeedbackRobot(clock, config['robot'])
        robot.stop_confirmation_timeout_s = float(config['safety']['stop_confirmation_timeout_s'])
        robot.read_delay = read_delay
        source = Source(clock, release_at=release_at, loss_at=loss_at, fine=fine,
                        release_during_at=release_during_at, short_y=short_y)
        worker = MagicMock()
        worker.start.return_value = {'simulation': True, 'bootstrap_phase': 'READY',
            'tool_voltage_type': 2, 'state': dict(enable_state=1, status=1, error=0,
                mode=1, current_force=24, temperature=30, actpos=1000)}
        worker.poll.return_value = worker.close.return_value = []
        episodes = MagicMock()
        episodes.status = {'state': 'IDLE', 'mode': 'rgb'}

        class FaultRecorder(SessionRecorder):
            def state(self, row):
                super().state(row)
                if recording_fault and self.row_count == 12:
                    self.telemetry.error = 'synthetic recording failure'

        with tempfile.TemporaryDirectory() as directory:
            config['recording']['root'] = directory
            config['_config_path'] = str(Path(directory) / 'trial.yaml')
            with patch.object(hardware, 'RealManBackend', return_value=robot), \
                 patch.object(hardware, 'XrSource', return_value=source), \
                 patch('teleop_toolkit.runtime.GripperWorker', return_value=worker), \
                 patch('teleop_toolkit.runtime.SessionRecorder', FaultRecorder), \
                 patch('teleop_toolkit.episode_recording.EpisodeRecorder', return_value=episodes), \
                 patch('builtins.input', return_value='OK'), \
                 patch('sys.stdout', new_callable=io.StringIO), \
                 patch('teleop_toolkit.runtime.time.monotonic', side_effect=clock.monotonic), \
                 patch('teleop_toolkit.runtime.time.monotonic_ns', side_effect=clock.monotonic_ns), \
                 patch('teleop_toolkit.runtime.time.sleep', side_effect=clock.sleep):
                error = None
                try:
                    run_live(config, enable_motion=True, seconds=.8)
                except RuntimeError as exc:
                    error = str(exc)
            path = next(task_root(directory, config['recording'].get('task_name')).rglob('session-*'))
            metadata = json.loads((path / 'session.json').read_text())
            rows = [json.loads(x) for x in (path / 'states.jsonl').read_text().splitlines()]
            events = [json.loads(x) for x in (path / 'events.jsonl').read_text().splitlines()]
        return SimpleNamespace(robot=robot, source=source, worker=worker, episodes=episodes,
            rows=rows, events=events, metadata=metadata, error=error)

    def test_coarse_uses_new_pose_preserves_a_and_records_timing(self):
        trial = self.exercise()
        self.assertIsNone(trial.error)
        self.assertGreater(len(trial.robot.sent_times), 0)
        self.assertGreater(trial.source.refresh_count, 0)
        row = next(r for r in trial.rows if r['command_pose'] is not None)
        self.assertEqual(row['xr']['timestamp_ns'] % 20_000_000, 8_000_000)
        self.assertGreaterEqual(row['control_timing']['decision_finished_ns'],
                                row['robot_read_finished_ns'])
        self.assertEqual(trial.worker.submit.call_count, 1)
        self.assertTrue(trial.episodes.observe.called)
        self.assertEqual(trial.metadata['telemetry']['incomplete_records'], 0)

    def test_grip_release_retains_verified_stop_and_no_following_targets(self):
        trial = self.exercise(release_at=15)
        self.assertIsNone(trial.error)
        release = next(e for e in trial.events if e['event'] == 'grip_release_observed')
        self.assertTrue(all(t < release['pc_monotonic_ns'] for t in trial.robot.sent_times))
        self.assertTrue(any(e['event'] == 'stop_confirmed' for e in trial.events))

    def test_refresh_tracking_loss_stops_and_does_not_dispatch_old_plan(self):
        trial = self.exercise(loss_at=15)
        self.assertIsNone(trial.error)
        loss = next(r for r in trial.rows if 'synthetic refresh tracking loss' in r['status'])
        self.assertTrue(all(t < loss['pc_monotonic_ns'] for t in trial.robot.sent_times))
        self.assertIsNone(loss['command_pose'])
        self.assertTrue(any(e['event'] == 'stop_confirmed' for e in trial.events))

    def test_fine_mode_and_episode_observation_work_with_refresh(self):
        trial = self.exercise(fine=True, release_at=15)
        self.assertIsNone(trial.error)
        self.assertTrue(any(r['control_mode'] == 'fine' and r['command_pose'] for r in trial.rows))
        self.assertTrue(trial.episodes.observe.called)
        self.assertEqual(trial.metadata['telemetry']['incomplete_records'], 0)

    def test_recording_failure_stops_motion_and_cannot_report_complete(self):
        trial = self.exercise(recording_fault=True)
        self.assertIn('synthetic recording failure', trial.error)
        self.assertTrue(trial.robot.sent_times)
        self.assertLessEqual(len(trial.robot.sent_times), 7)
        self.assertEqual(trial.metadata['result'], 'recording_fault')
        self.assertTrue(trial.metadata['telemetry']['error'])
        self.assertTrue(trial.robot.closed and trial.source.closed)

    def test_y_press_released_during_feedback_still_switches_mode(self):
        trial = self.exercise(fine=True, short_y=True, release_at=15)
        self.assertIsNone(trial.error)
        self.assertTrue(any(r['control_mode'] == 'fine' and r['command_pose'] for r in trial.rows))

    def test_release_seen_after_feedback_stops_in_same_iteration(self):
        trial = self.exercise(release_during_at=15)
        self.assertIsNone(trial.error)
        released = next(r for r in trial.rows if r['xr'] and r['xr']['timestamp_ns'] == 308_000_000)
        self.assertEqual(released['xr']['grip'], 0.)
        self.assertIsNone(released['command_pose'])
        self.assertTrue(all(t < released['pc_monotonic_ns'] for t in trial.robot.sent_times))
        self.assertTrue(any(e['event'] == 'stop_confirmed' for e in trial.events))

    def test_refresh_does_not_mask_feedback_deadline_violation(self):
        trial = self.exercise(read_delay=.25)
        self.assertIsNone(trial.error)
        self.assertEqual(trial.robot.sent_times, [])
        self.assertEqual(trial.source.refresh_count, 0)
        self.assertTrue(any(r['status'] == 'robot_read_exceeded_xr_deadline' for r in trial.rows))


if __name__ == '__main__':
    unittest.main()
