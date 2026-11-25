"""Recording ends the live session; virtual devices prove stop/cutoff order."""
from copy import deepcopy
import io
import json
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import MagicMock, patch

from published_profile import simulated_full_profile
from teleop_toolkit import hardware
from teleop_toolkit.config import validate_config
from teleop_toolkit.episode_keys import EpisodeKeys
from teleop_toolkit.runtime import run_live
from test_speed_experiment_runtime import ExperimentSource, ExperimentRobot
from test_full_function_limits import VirtualClock


class ExitSource(ExperimentSource):
    def read(self):
        frame = super().read()
        frame.right_grip = float(self.i >= 5)
        frame.right_trigger = float(self.i == 3)
        frame.right_pose[0] = .2 + max(0, self.i-5)*.001
        return frame

    def read_motion_controls(self):
        data = super().read_motion_controls()
        data.update(right_axis=(0., 0.), left_axis=(0., 0.), left_y=False)
        return data

    def read_left_controls(self):
        data = super().read_left_controls()
        data['trigger'] = float(self.i >= 12)
        return data


class ExitEpisodes:
    """Synthetic recording endpoint; actual key admission and real state rows."""
    def __init__(self, clock):
        self.clock = clock
        self.keys = EpisodeKeys()
        self.status = dict(state='RECORDING', mode='rgb', session_stop_requested=False,
                           actual_start_ns=clock.monotonic_ns())
        self.rows = []
        self.camera_stop_ns = None
        self.interrupted = None

    def observe_controls(self, left=None):
        if self.status['session_stop_requested']:
            return
        for event in self.keys.update(left, 'RECORDING', now_ns=self.clock.monotonic_ns()):
            if event['kind'] == 'stop':
                self.status.update(session_stop_requested=True, session_stop_requested_ns=event['timestamp_ns'])

    def observe(self, row, left=None):
        self.observe_controls(left)
        self.rows.append(deepcopy(row))

    def request_stop(self, *, timestamp_ns=None, interrupted=False, **kwargs):
        self.camera_stop_ns = timestamp_ns
        self.interrupted = interrupted
        self.status['state'] = 'SAVING'
        return True

    def close(self, **kwargs):
        self.status['state'] = 'CLOSED'


class RecordingExitTests(unittest.TestCase):
    def exercise(self, *, coast_s=0., expert_data=False):
        config = simulated_full_profile()
        config['recording']['episodes']['states_only_while_recording'] = expert_data
        config['control']['unlimited_motion_budget'] = True
        config['control']['motion_budget_s'] = None
        clock = VirtualClock()
        robot = ExperimentRobot(clock, config['robot'], slow_stop=bool(coast_s), slow_stop_s=coast_s)
        robot.stop_confirmation_timeout_s = 2.5
        source = ExitSource(config, clock)
        worker = MagicMock()
        worker.start.return_value = dict(bootstrap_phase='READY', tool_voltage_type=2,
            state=dict(enable_state=1, status=1, error=0, mode=1, actpos=1000, current_force=24, temperature=30))
        worker.poll.return_value = worker.close.return_value = []
        episodes = ExitEpisodes(clock)
        error, result = None, None
        with tempfile.TemporaryDirectory() as temporary:
            config['recording']['root'] = temporary
            config['_config_path'] = str(Path(temporary)/'trial.yaml')
            with patch.object(hardware, 'RealManBackend', return_value=robot), \
                 patch.object(hardware, 'XrSource', return_value=source), \
                 patch('teleop_toolkit.runtime.GripperWorker', return_value=worker), \
                 patch('teleop_toolkit.episode_recording.EpisodeRecorder', return_value=episodes), \
                 patch('builtins.input', return_value='OK'), \
                 patch('sys.stdout', new_callable=io.StringIO) as console, \
                 patch('teleop_toolkit.runtime.time.monotonic', side_effect=clock.monotonic), \
                 patch('teleop_toolkit.runtime.time.monotonic_ns', side_effect=clock.monotonic_ns), \
                 patch('teleop_toolkit.runtime.time.sleep', side_effect=clock.sleep):
                try:
                    result = run_live(config, enable_motion=True, seconds=10.)
                except RuntimeError as exc:
                    error = str(exc)
            session, = (Path(temporary)/'default').glob('*/session-*')
            metadata = json.loads((session/'session.json').read_text())
            events = [json.loads(line) for line in (session/'events.jsonl').read_text().splitlines()]
        return SimpleNamespace(result=result, error=error, metadata=metadata, events=events,
                               robot=robot, source=source, episodes=episodes, console=console.getvalue())

    def test_trigger_prevents_same_tick_target_and_exits_without_ctrl_c(self):
        trial = self.exercise()
        self.assertIsNone(trial.error, trial.console)
        self.assertEqual(trial.result['result'], 'recording_stop')
        self.assertEqual(trial.source.i, 12)
        request = next(e for e in trial.events if e['event'] == 'recording_session_stop_requested')
        self.assertTrue(trial.robot.sent_times)
        self.assertTrue(all(t < request['pc_monotonic_ns'] for t in trial.robot.sent_times))
        self.assertEqual(trial.metadata['stop_unconfirmed'] if 'stop_unconfirmed' in trial.metadata else 0, 0)
        self.assertTrue(trial.robot.closed and trial.source.closed)

    def test_camera_cutoff_waits_for_confirmation_and_tail_feedback_is_recorded(self):
        trial = self.exercise(coast_s=1.6)
        self.assertIsNone(trial.error, trial.console)
        self.assertEqual(trial.result['result'], 'recording_stop')
        stop = next(e for e in trial.events if e['event'] == 'stop_requested')
        confirmed = next(e for e in trial.events if e['event'] == 'stop_confirmed')
        self.assertGreater(confirmed['elapsed_ms'], 1500.)
        self.assertLess(confirmed['elapsed_ms'], 2500.)
        self.assertGreaterEqual(trial.episodes.camera_stop_ns, confirmed['pc_monotonic_ns'])
        tail = [r for r in trial.episodes.rows if r['status'] == 'recording_stop_wait']
        self.assertGreater(len(tail), 50)
        self.assertGreater(tail[-1]['state_timestamp_ns'], stop['pc_monotonic_ns']+1_500_000_000)
        self.assertTrue(all(row['command_joint_deg'] is None for row in tail))
        self.assertFalse(trial.episodes.interrupted)

    def test_unconfirmed_stop_exits_as_fault_and_marks_recording_incomplete(self):
        trial = self.exercise(coast_s=3.)
        self.assertIn('Arm stop not confirmed', trial.error or '', trial.console)
        self.assertEqual(trial.metadata['result'], 'fault_stop_failed')
        self.assertTrue(trial.episodes.interrupted)
        request = next(e for e in trial.events if e['event'] == 'recording_session_stop_requested')
        self.assertTrue(all(t < request['pc_monotonic_ns'] for t in trial.robot.sent_times))

    def test_expert_state_window_keeps_stop_tail_until_arm_confirmation(self):
        trial = self.exercise(coast_s=1.6, expert_data=True)
        self.assertIsNone(trial.error, trial.console)
        self.assertEqual(trial.result['result'], 'recording_stop')
        confirmed = next(e for e in trial.events if e['event'] == 'stop_confirmed')
        self.assertGreaterEqual(trial.episodes.camera_stop_ns, confirmed['pc_monotonic_ns'])
        tail = [r for r in trial.episodes.rows if r['status'] == 'recording_stop_wait']
        self.assertGreater(len(tail), 50)
        self.assertEqual(trial.metadata['rows'], len(trial.episodes.rows))
        self.assertTrue(all(r['command_joint_deg'] is None for r in tail))

    def test_invalid_exit_policy_is_rejected(self):
        config = simulated_full_profile()
        for value in ('true', 1, None):
            config['recording']['episodes']['stop_session_on_trigger'] = value
            with self.subTest(value=value), self.assertRaisesRegex(ValueError, 'stop_session_on_trigger'):
                validate_config(config)


if __name__ == '__main__':
    unittest.main()
