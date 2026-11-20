"""Task separation and labels use temporary folders and synthetic data only."""
from copy import deepcopy
import io
import json
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch

from teleop_toolkit import cli
from teleop_toolkit.config import load_config
from teleop_toolkit.recording import SessionRecorder
from teleop_toolkit.recording_paths import task_name, task_root
from teleop_toolkit.runtime import run_demo


class RecordingTaskTests(unittest.TestCase):
    def test_repeated_sessions_share_task_parent_and_other_tasks_remain_separate(self):
        with tempfile.TemporaryDirectory() as directory:
            base = Path(directory)
            old = base / 'session-old'
            old.mkdir()
            (old / 'keep.txt').write_text('old recording')
            paths = []
            for name in ('pick_cup', 'pick_cup', '放置杯子'):
                recorder = SessionRecorder(base, {'simulation': True}, task_name=name)
                paths.append(recorder.path)
                recorder.state({'pc_monotonic_ns': 1, 'joint_deg': [0.] * 6})
                recorder.close(result='completed')
                data = json.loads((recorder.path / 'session.json').read_text())
                self.assertEqual(data['task_name'], name)
                self.assertEqual(data['task_root'], str(base / name))
                self.assertEqual(recorder.path.parent, base / name)
                self.assertEqual(data['rows'], 1)
            self.assertEqual(len(set(paths)), 3)
            self.assertEqual(len(list((base / 'pick_cup').glob('session-*'))), 2)
            self.assertEqual(len(list((base / '放置杯子').glob('session-*'))), 1)
            self.assertEqual((old / 'keep.txt').read_text(), 'old recording')

    def test_invalid_name_or_symlink_cannot_redirect_or_create_session(self):
        with tempfile.TemporaryDirectory() as directory, tempfile.TemporaryDirectory() as outside:
            base = Path(directory)
            (base / 'alias').symlink_to(outside, target_is_directory=True)
            (base / 'file').write_text('keep')
            for name in ('', '.', '..', '../escape', '/tmp/task', 'a/b', 'a\\b',
                         'with space', 'line\nfeed', 'x'*65, 1, None, True):
                with self.subTest(name=name), self.assertRaises(ValueError):
                    task_name(name)
            for name in ('alias', 'file', '../escape'):
                with self.subTest(name=name), self.assertRaises(ValueError):
                    SessionRecorder(base, {}, task_name=name)
            self.assertEqual(list(Path(outside).iterdir()), [])
            self.assertEqual((base / 'file').read_text(), 'keep')
            self.assertEqual(list(base.glob('session-*')), [])

    def test_legacy_recorder_without_task_preserves_existing_parent_layout(self):
        with tempfile.TemporaryDirectory() as directory:
            recorder = SessionRecorder(directory, {})
            recorder.close()
            self.assertEqual(recorder.path.parent, Path(directory))
            self.assertEqual(task_root(directory), Path(directory))

    def test_episode_worker_receives_task_labels_and_trigger_mapping(self):
        captured = []
        class Episodes:
            status = {'state': 'IDLE', 'mode': 'rgb'}
            def __init__(self, config, root, metadata):
                captured.append((root, deepcopy(metadata)))
            def close(self, **kwargs):
                pass
        with tempfile.TemporaryDirectory() as directory, patch.dict('sys.modules', {
                'teleop_toolkit.episode_recording': SimpleNamespace(EpisodeRecorder=Episodes)}):
            recorder = SessionRecorder(directory, {}, task_name='pick_cup', episode_config={'enabled': True})
            recorder.close()
            episode_root, metadata = captured[0]
            self.assertEqual(episode_root, recorder.path / 'episodes')
            self.assertEqual(episode_root.parents[1], Path(directory) / 'pick_cup')
            self.assertEqual(metadata['task_name'], 'pick_cup')
            self.assertIn('left Trigger', metadata['recording_input']['episode_start_gesture'])
            self.assertFalse(metadata['recording_input']['held_trigger_repeats'])

    def test_demo_records_task_label_at_actual_session_path_without_devices(self):
        config = load_config()
        config['recording']['task_name'] = 'simulation_task'
        with tempfile.TemporaryDirectory() as directory:
            config['recording']['root'] = directory
            result = run_demo(config, steps=5, dry_run=True)
            path = Path(result['session'])
            self.assertEqual(path.parent, Path(directory) / 'simulation_task')
            self.assertEqual(json.loads((path / 'session.json').read_text())['task_name'], 'simulation_task')

    def test_read_only_cli_task_override_is_validated_before_hardware_entry(self):
        with patch('teleop_toolkit.episode_runtime.run_record_only', return_value={}) as run, \
             patch('sys.stdout', new_callable=io.StringIO):
            cli.main(['record-episodes', '--task', '抓取杯子'])
        self.assertEqual(run.call_args.args[0]['recording']['task_name'], '抓取杯子')
        with patch('teleop_toolkit.episode_runtime.run_record_only') as run, \
             patch('sys.stderr', new_callable=io.StringIO):
            with self.assertRaises(SystemExit):
                cli.main(['record-episodes', '--task', '../escape'])
        run.assert_not_called()


if __name__ == '__main__':
    unittest.main()
