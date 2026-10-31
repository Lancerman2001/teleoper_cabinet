import hashlib
import json
from pathlib import Path
import tempfile
import unittest

import yaml

from teleop_toolkit.config import load_config
from teleop_toolkit.one_shot import OneShotRun


class OneShotTests(unittest.TestCase):
    def setUp(self):
        self.directory = tempfile.TemporaryDirectory()
        self.addCleanup(self.directory.cleanup)
        self.root = Path(self.directory.name)
        self.normal = self.root / 'normal.yaml'
        self.original = load_config()
        self.original.pop('_config_path', None)
        self.normal.write_text(yaml.safe_dump(self.original))
        self.temporary = self.root / 'one-shot.yaml'
        self.temporary.write_text('# temporary profile\n')
        self.config = {'_config_path': str(self.temporary),
                       'control': {'one_shot_restore_config': str(self.normal)}}

    def test_authority_is_consumed_once_even_if_first_run_never_finishes(self):
        first = OneShotRun(self.config)
        first.claim()
        with self.assertRaisesRegex(RuntimeError, 'already been consumed'):
            OneShotRun(self.config).claim()
        self.assertEqual(json.loads(first.marker.read_text())['phase'], 'claimed')

    def test_finish_on_normal_end_and_fault_preserves_normal_file_byte_for_byte(self):
        before = self.normal.read_bytes()
        for result in ('operator_stop', 'fault'):
            with self.subTest(result=result):
                self.config['_config_path'] = str(self.root / (result + '.yaml'))
                run = OneShotRun(self.config)
                run.claim()
                record = run.finish(result, None if result == 'operator_stop' else 'synthetic failure')
                self.assertTrue(record['normal_config_unchanged'])
                self.assertTrue(record['temporary_mode_authority_expired'])
                self.assertEqual(self.normal.read_bytes(), before)
                self.assertEqual(record['normal_config_sha256'], hashlib.sha256(before).hexdigest())
                with self.assertRaisesRegex(RuntimeError, 'already been consumed'):
                    OneShotRun(self.config).claim()

    def test_changed_normal_file_is_reported_and_never_overwritten(self):
        run = OneShotRun(self.config)
        run.claim()
        self.normal.write_text(self.normal.read_text() + '# operator edit\n')
        edited = self.normal.read_bytes()
        with self.assertRaisesRegex(RuntimeError, 'changed or disappeared'):
            run.finish('operator_stop')
        self.assertEqual(self.normal.read_bytes(), edited)
        self.assertFalse(json.loads(run.marker.read_text())['normal_config_unchanged'])

    def test_restore_must_exist_and_cannot_be_the_same_temporary_file(self):
        self.config['control']['one_shot_restore_config'] = str(self.root / 'missing.yaml')
        with self.assertRaises(FileNotFoundError):
            OneShotRun(self.config).claim()
        self.config['control']['one_shot_restore_config'] = str(self.temporary)
        with self.assertRaisesRegex(ValueError, 'different normal profile'):
            OneShotRun(self.config).claim()

    def test_restore_cannot_chain_to_another_free_workspace_profile(self):
        self.original['robot']['stop_mode'] = 'quick'
        self.original['control'].update(trial_mode=True, one_shot_free_workspace=True,
            verify_grip_stop=True, one_shot_restore_config=str(self.normal))
        self.original['safety'].update(intent_policy='bounded', command_workspace_margin_m=0)
        self.normal.write_text(yaml.safe_dump(self.original))
        with self.assertRaisesRegex(ValueError, 'cannot itself be a one-shot'):
            OneShotRun(self.config).claim()


if __name__ == '__main__':
    unittest.main()
