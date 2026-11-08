"""Published examples stay private, portable and unable to authorize motion."""
from copy import deepcopy
import io
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import patch

import yaml

from teleop_toolkit import cli, trial_launcher
from teleop_toolkit.config import load_config, validate_config
from teleop_toolkit.gripper_startup import run_gripper_startup
from teleop_toolkit.runtime import run_live


TOOLKIT = Path(__file__).resolve().parents[1]
REPOSITORY = TOOLKIT.parent
TEMPLATES = ('config.yaml', 'config.normal-restore.yaml',
             'config.full-function.template.yaml', 'config.gripper-startup-ab.yaml',
             'config.recording-d435.yaml')
TEMPLATES += ('config.full-function.unlimited.yaml', 'config.full-function.60s.yaml',
              'config.wrist-recovery.template.yaml')


class ReleaseDefaultsTests(unittest.TestCase):
    def assert_files_unchanged(self, before):
        self.assertEqual(before, {path: path.read_bytes() for path in before})

    def snapshot_templates(self):
        return {TOOLKIT / name: (TOOLKIT / name).read_bytes() for name in TEMPLATES}

    def test_five_published_templates_have_no_site_address_or_confirmation(self):
        for name in TEMPLATES:
            with self.subTest(template=name):
                config = load_config(TOOLKIT / name)
                self.assertEqual(config['robot']['ip'], '192.0.2.1')
                self.assertIs(config['safety']['axes_confirmed'], False)
                self.assertIs(config['safety']['emergency_stop_confirmed'], False)
                fine = config['control'].get('fine', {})
                if fine.get('enabled'):
                    self.assertIs(fine['axes_confirmed'], False)
                cameras = [config['recording']['camera'],
                    config['recording'].get('episodes', {}).get('camera', {})]
                self.assertTrue(all(camera.get('serial') is None for camera in cameras))
                with self.assertRaises(ValueError):
                    validate_config(config, motion=True)

    def test_full_template_uses_a_relative_user_local_restore_profile(self):
        path = TOOLKIT / 'config.full-function.template.yaml'
        raw = yaml.safe_load(path.read_text())
        restore = Path(raw['control']['one_shot_restore_config'])
        self.assertFalse(restore.is_absolute())
        self.assertEqual(restore.name, 'config.normal-restore.local.yaml')
        self.assertNotIn('..', restore.parts)
        for name in TEMPLATES:
            raw = yaml.safe_load((TOOLKIT / name).read_text())
            self.assertFalse(Path(raw['recording']['root']).is_absolute())

    def test_unconfirmed_run_rejects_before_prompt_or_device_construction(self):
        for name in TEMPLATES:
            if name == 'config.gripper-startup-ab.yaml':
                continue
            config = load_config(TOOLKIT / name)
            before = deepcopy(config)
            with self.subTest(template=name), \
                 patch('builtins.input') as confirmation, \
                 patch('teleop_toolkit.hardware.RealManBackend') as backend, \
                 patch('teleop_toolkit.hardware.XrSource') as source, \
                 patch('teleop_toolkit.runtime.GripperWorker') as worker, \
                 patch('teleop_toolkit.runtime.SessionRecorder') as recorder:
                with self.assertRaises(ValueError):
                    run_live(config, enable_motion=True)
                for endpoint in (confirmation, backend, source, worker, recorder):
                    endpoint.assert_not_called()
                self.assertEqual(config, before)

    def test_unconfirmed_gripper_rejects_before_prompt_or_device_construction(self):
        config = load_config(TOOLKIT / 'config.gripper-startup-ab.yaml')
        before = deepcopy(config)
        with patch('builtins.input') as confirmation, \
             patch('teleop_toolkit.hardware.RealManBackend') as backend, \
             patch('teleop_toolkit.hardware.XrSource') as source, \
             patch('teleop_toolkit.gripper_startup.GripperWorker') as worker, \
             patch('teleop_toolkit.gripper_startup._SDKDriver') as reader, \
             patch('teleop_toolkit.gripper_startup.SessionRecorder') as recorder:
            with self.assertRaises(ValueError):
                run_gripper_startup(config, enable_motion=True)
            for endpoint in (confirmation, backend, source, worker, reader, recorder):
                endpoint.assert_not_called()
        self.assertEqual(config, before)

    def test_cli_cannot_promote_example_confirmation_flags(self):
        before = self.snapshot_templates()
        cases = (('config.full-function.template.yaml', 'run'),
                 ('config.gripper-startup-ab.yaml', 'gripper-startup-test'))
        for name, command in cases:
            with self.subTest(command=command), \
                 patch('builtins.input') as confirmation, \
                 patch('sys.stderr', new_callable=io.StringIO), \
                 patch('teleop_toolkit.hardware.RealManBackend') as backend, \
                 patch('teleop_toolkit.hardware.XrSource') as source, \
                 patch('teleop_toolkit.runtime.GripperWorker') as live_worker, \
                 patch('teleop_toolkit.gripper_startup.GripperWorker') as cold_worker:
                with self.assertRaises(SystemExit) as exited:
                    cli.main(['--config', str(TOOLKIT / name), command, '--enable-motion'])
                self.assertEqual(exited.exception.code, 1)
                for endpoint in (confirmation, backend, source, live_worker, cold_worker):
                    endpoint.assert_not_called()
        self.assert_files_unchanged(before)

    def test_default_launcher_prepare_only_does_not_confirm_generate_or_consume(self):
        before = self.snapshot_templates()
        with tempfile.TemporaryDirectory() as temporary:
            output = Path(temporary) / 'runs'
            with patch.object(trial_launcher, 'DEFAULT_OUTPUT_DIR', output), \
                 patch('teleop_toolkit.cli.main') as live_cli, \
                 patch('builtins.input') as confirmation, \
                 patch('sys.stderr', new_callable=io.StringIO):
                self.assertEqual(trial_launcher.main(['--prepare-only']), 1)
            confirmation.assert_not_called()
            live_cli.assert_not_called()
            self.assertEqual(list(output.glob('*.yaml')), [])
            self.assertEqual(list(output.glob('*.consumed.json')), [])
        self.assert_files_unchanged(before)

    def test_full_test_wrapper_rejects_the_default_template_offline(self):
        before = self.snapshot_templates()
        with tempfile.TemporaryDirectory() as temporary:
            work = Path(temporary)
            # Preserve the real shell route while keeping its log/output dirs
            # temporary. The package still loads the published default template.
            for name in ('full_test.sh', 'run_in_env.sh'):
                shutil.copy2(REPOSITORY / name, work / name)
            (work / 'toolkit').symlink_to(TOOLKIT, target_is_directory=True)
            output = work / 'runs'
            env = dict(os.environ, TELEOP_PYTHON=sys.executable,
                       TELEOP_ENV_PREFIX=sys.prefix)
            result = subprocess.run(['bash', str(work / 'full_test.sh'), '--prepare-only',
                '--output-dir', str(output)], cwd=temporary, env=env, text=True,
                capture_output=True, timeout=15)
            self.assertEqual(result.returncode, 1, result.stdout + result.stderr)
            self.assertIn('emergency_stop_confirmed', result.stdout + result.stderr)
            self.assertEqual(list(output.glob('*.yaml')), [])
            self.assertEqual(list(output.glob('*.consumed.json')), [])
        self.assert_files_unchanged(before)


if __name__ == '__main__':
    unittest.main()
