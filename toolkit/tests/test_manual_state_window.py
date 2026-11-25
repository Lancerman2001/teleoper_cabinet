"""Manual expert-data boundaries, including a spawned synthetic camera worker."""
from copy import deepcopy
import json
from pathlib import Path
import tempfile
import time
import unittest
from unittest.mock import patch

from teleop_toolkit.config import load_config, validate_config
from teleop_toolkit.episode_recording import EpisodeRecorder
from teleop_toolkit.recording import SessionRecorder
from test_episode_recording import FakeCapture, read_rows


class ControlledEpisodes:
    def __init__(self):
        self.status = dict(state='IDLE', mode='rgb', actual_start_ns=None)
        self.controls = []
        self.rows = []

    def observe_controls(self, left=None):
        self.controls.append(deepcopy(left))
        if left == {'start': True}:
            self.status['state'] = 'STARTING'

    def observe(self, row, left=None):
        self.rows.append(deepcopy(row))

    def close(self, **kwargs):
        self.status['state'] = 'CLOSED'


class ManualStateWindowTests(unittest.TestCase):
    def sample(self, stamp, **extra):
        return dict(pc_monotonic_ns=1000, state_timestamp_ns=stamp,
                    joint_deg=[1.] * 6, **extra)

    def test_idle_startup_delayed_samples_and_saving_never_enter_either_state_sink(self):
        for asynchronous in (False, True):
            with self.subTest(asynchronous=asynchronous), tempfile.TemporaryDirectory() as root:
                episodes = ControlledEpisodes()
                with patch('teleop_toolkit.episode_recording.EpisodeRecorder', return_value=episodes):
                    recorder = SessionRecorder(root, {},
                        episode_config=dict(enabled=True, states_only_while_recording=True),
                        telemetry_config={'async': asynchronous})
                self.addCleanup(recorder.close)
                recorder.state(self.sample(90, status='initializing'))
                recorder.state(self.sample(100, left_controls={'start': True}))
                self.assertEqual(episodes.status['state'], 'STARTING')
                recorder.state(self.sample(150, status='camera_starting'))
                self.assertEqual(recorder.row_count, 0)
                self.assertEqual(episodes.rows, [])
                self.assertEqual((recorder.path/'states.jsonl').read_text(), '')
                if asynchronous:
                    self.assertEqual(recorder.telemetry.enqueued, 0)

                episodes.status.update(state='RECORDING', actual_start_ns=200)
                # This row is delivered after start, but its JOINT measurement
                # predates the camera. Submission time must not admit it.
                recorder.state(self.sample(199))
                recorder.state(self.sample(200))
                episodes.status['session_stop_requested'] = True
                recorder.state(self.sample(220, status='recording_stop_wait'))
                episodes.status['state'] = 'SAVING'
                recorder.state(self.sample(230))
                recorder.close(result='recording_stop')

                rows = read_rows(recorder.path/'states.jsonl')
                self.assertEqual([r['state_timestamp_ns'] for r in rows], [200, 220])
                self.assertEqual([r['session_state_index'] for r in rows], [0, 1])
                self.assertEqual([r['state_timestamp_ns'] for r in episodes.rows], [200, 220])
                self.assertEqual(rows[-1]['status'], 'recording_stop_wait')
                meta = json.loads((recorder.path/'session.json').read_text())
                self.assertEqual(meta['rows'], 2)
                self.assertEqual(meta['state_recording_scope'], 'manual_camera_episode')
                self.assertEqual(meta['state_recording_window'], dict(discarded_rows=5,
                    first_state_timestamp_ns=200, last_state_timestamp_ns=220))

    def test_never_starting_leaves_empty_state_files_but_keeps_diagnostic_events(self):
        with tempfile.TemporaryDirectory() as root:
            with patch('teleop_toolkit.episode_recording.EpisodeRecorder', return_value=ControlledEpisodes()):
                recorder = SessionRecorder(root, {},
                    episode_config=dict(enabled=True, states_only_while_recording=True))
            self.addCleanup(recorder.close)
            recorder.event(dict(event='startup_preparation_completed'))
            recorder.state(self.sample(100))
            recorder.close(result='operator_stop')
            self.assertEqual(read_rows(recorder.path/'states.jsonl'), [])
            self.assertEqual(read_rows(recorder.path/'events.jsonl')[0]['event'],
                             'startup_preparation_completed')
            self.assertEqual(recorder.metadata['state_recording_window']['first_state_timestamp_ns'], None)

    def test_input_observation_fault_is_visible_even_with_no_saved_states(self):
        episodes = ControlledEpisodes()
        with tempfile.TemporaryDirectory() as root:
            with patch('teleop_toolkit.episode_recording.EpisodeRecorder', return_value=episodes):
                recorder = SessionRecorder(root, {},
                    episode_config=dict(enabled=True, states_only_while_recording=True))
            self.addCleanup(recorder.close)
            with patch.object(episodes, 'observe_controls', side_effect=OSError('synthetic recorder failure')):
                recorder.state(self.sample(100))
            self.assertIn('synthetic recorder failure', recorder.episode_status['error'])
            recorder.close(result='fault')
            self.assertTrue(recorder.metadata['episode_recording_failed'])
            self.assertEqual(read_rows(recorder.path/'states.jsonl'), [])

    def test_all_published_recording_profiles_enable_manual_state_window(self):
        toolkit = Path(__file__).resolve().parents[1]
        for name in ('config.full-function.template.yaml', 'config.full-function.unlimited.yaml',
                     'config.full-function.60s.yaml', 'config.recording-d435.yaml'):
            with self.subTest(profile=name):
                config = load_config(toolkit/name)
                validate_config(config)
                self.assertIs(config['recording']['episodes']['states_only_while_recording'], True)

    def test_invalid_policy_and_disabled_episodes_are_rejected(self):
        config = load_config()
        for value in ('true', 1, None):
            config['recording']['episodes'] = dict(enabled=True, states_only_while_recording=value)
            with self.subTest(value=value), self.assertRaisesRegex(ValueError, 'states_only_while_recording'):
                validate_config(config)
        config['recording']['episodes'] = dict(enabled=False, states_only_while_recording=True)
        with self.assertRaisesRegex(ValueError, '启用分段录制'):
            validate_config(config)


class SpawnedExpertDataTests(unittest.TestCase):
    def test_trigger_bounds_both_state_files_and_restarts_delta_baseline(self):
        with tempfile.TemporaryDirectory() as root:
            def synthetic_episode(options, path, metadata):
                return EpisodeRecorder(options, path, metadata, camera_factory=FakeCapture)

            with patch('teleop_toolkit.episode_recording.EpisodeRecorder', new=synthetic_episode):
                recorder = SessionRecorder(root, {'simulation': True}, episode_config=dict(
                    enabled=True, states_only_while_recording=True, stop_session_on_trigger=True,
                    prewarm=True, prewarm_s=.1, mode='rgb', camera={}),
                    telemetry_config={'async': True})
            self.addCleanup(recorder.close)

            def feed(q=1., trigger=0., stamp=None, status='teleop'):
                now = time.monotonic_ns()
                recorder.state(dict(pc_monotonic_ns=now, state_timestamp_ns=now if stamp is None else stamp,
                    joint_deg=[q]*6, status=status, command_joint_deg=None,
                    left_controls=dict(valid=True, timestamp_ns=now, stream_timestamp_ns=now,
                        pc_read_ns=now, stream_pc_read_ns=now, trigger=trigger, grip=0, x=False, y=False)))
                return recorder.episode_status

            def wait(predicate, *, q=1., feed_states=True):
                deadline = time.monotonic()+4
                while time.monotonic() < deadline:
                    status = feed(q) if feed_states else recorder.episode_status
                    if predicate(status):
                        return status
                    time.sleep(.005)
                self.fail(str(recorder.episode_status))

            recorder.episodes.prewarm_camera()
            wait(lambda s: s['camera_state'] == 'READY' and s['input_ready'], q=90.)
            # Waiting to start, including camera prewarm, saves no expert rows.
            for _ in range(3):
                feed(90.)
            self.assertEqual(recorder.row_count, 0)
            self.assertFalse((recorder.path/'episodes').exists())
            pre_start_sample = time.monotonic_ns()
            self.assertEqual(feed(trigger=1.)['state'], 'STARTING')
            ready = wait(lambda s: s['state'] == 'RECORDING')
            feed(999., stamp=pre_start_sample)
            wait(lambda s: s['counts'].get('rgb', 0) >= 5, q=2.)
            stopped = feed(2., trigger=1.)
            self.assertTrue(stopped['session_stop_requested'])
            self.assertEqual(stopped['state'], 'RECORDING')
            for _ in range(3):
                feed(2., status='recording_stop_wait')
                time.sleep(.01)
            cutoff = time.monotonic_ns()
            recorder.episodes.request_stop(timestamp_ns=cutoff)
            feed(888.)
            done = wait(lambda s: s['state'] == 'IDLE', feed_states=False)
            recorder.close(result='recording_stop')

            episode = Path(done['path'])
            outer = read_rows(recorder.path/'states.jsonl')
            states = read_rows(episode/'states.jsonl')
            frames = read_rows(episode/'frames.jsonl')
            self.assertGreater(len(states), 5)
            self.assertEqual([r['state_timestamp_ns'] for r in outer],
                             [r['state_timestamp_ns'] for r in states])
            self.assertEqual([r['session_state_index'] for r in outer], list(range(len(outer))))
            self.assertEqual(states[0]['state_index'], 0)
            self.assertTrue(states[0]['delta_baseline'])
            self.assertIsNone(states[0]['measured_dq_deg'])
            self.assertEqual(states[0]['measured_dq_from_first_deg'], [0.]*6)
            self.assertTrue(all(r['joint_deg'][0] in (1., 2.) for r in states))
            self.assertTrue(all(ready['actual_start_ns'] <= r['state_timestamp_ns'] <= cutoff for r in states))
            self.assertTrue(all(ready['actual_start_ns'] <= r['timestamp_ns'] <= cutoff for r in frames))
            self.assertEqual([r['status'] for r in states[-3:]], ['recording_stop_wait']*3)
            self.assertEqual(done['last_result'], 'completed')
            self.assertFalse(recorder.metadata['episode_recording_failed'])


if __name__ == '__main__':
    unittest.main()
