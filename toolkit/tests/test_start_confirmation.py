"""OK confirmation gates: no SDK connections or actuator calls."""
from copy import deepcopy
import io
from pathlib import Path
from types import SimpleNamespace
import unittest
from unittest.mock import patch

from teleop_toolkit.config import load_config
from teleop_toolkit.confirmation import require_start_confirmation
from teleop_toolkit.gripper_startup import run_gripper_startup
from teleop_toolkit.runtime import run_live


VALID = ('OK', 'ok', 'Ok', 'oK', ' \tOk\n')
INVALID = ('ENABLE', 'enable', '', '   ', 'yes', 'okay', 'o k', 'ok now', '0K')


class ReachedDeviceConstruction(RuntimeError):
    pass


class StartConfirmationTests(unittest.TestCase):
    def live_config(self):
        c = deepcopy(load_config())
        c['safety']['axes_confirmed'] = c['safety']['emergency_stop_confirmed'] = True
        c['safety']['workspace'] = {axis: {'min': -1., 'max': 1.} for axis in 'xyz'}
        return c

    def cold_config(self):
        path = Path(__file__).resolve().parents[1] / 'config.gripper-startup-ab.yaml'
        config = load_config(path)
        # Exercise OK after explicit synthetic site confirmation. The shipped
        # template itself still rejects motion before the confirmation prompt.
        self.assertFalse(config['safety']['emergency_stop_confirmed'])
        config['safety']['emergency_stop_confirmed'] = True
        return config

    def test_case_and_surrounding_whitespace_are_accepted(self):
        for value in VALID:
            with self.subTest(value=value), patch('builtins.input', return_value=value) as request:
                require_start_confirmation('输入 OK: ', 'declined')
                request.assert_called_once_with('输入 OK: ')

    def test_old_token_and_other_values_are_not_confirmation(self):
        for value in INVALID:
            with self.subTest(value=value), patch('builtins.input', return_value=value):
                with self.assertRaisesRegex(RuntimeError, '^declined$'):
                    require_start_confirmation('输入 OK: ', 'declined')

    def test_eof_or_interrupt_never_turns_into_confirmation(self):
        for error in (EOFError, KeyboardInterrupt):
            with self.subTest(error=error), patch('builtins.input', side_effect=error):
                with self.assertRaises(error):
                    require_start_confirmation('输入 OK: ', 'declined')

    def test_live_entry_accepts_all_ok_spellings_before_constructing_backend(self):
        for value in VALID:
            with self.subTest(value=value), patch('builtins.input', return_value=value), \
                 patch('sys.stdout', new_callable=io.StringIO), \
                 patch('teleop_toolkit.hardware.RealManBackend',
                       side_effect=ReachedDeviceConstruction('accepted')) as backend:
                with self.assertRaises(ReachedDeviceConstruction):
                    run_live(self.live_config(), enable_motion=True)
                backend.assert_called_once()

    def test_live_entry_rejects_before_any_device_is_constructed(self):
        for value in INVALID:
            with self.subTest(value=value), patch('builtins.input', return_value=value), \
                 patch('sys.stdout', new_callable=io.StringIO), \
                 patch('teleop_toolkit.hardware.RealManBackend') as backend, \
                 patch('teleop_toolkit.hardware.XrSource') as source:
                with self.assertRaisesRegex(RuntimeError, '未启用运动'):
                    run_live(self.live_config(), enable_motion=True)
                backend.assert_not_called()
                source.assert_not_called()

    def test_cold_entry_accepts_ok_before_reading_or_actuating_gripper(self):
        for value in VALID:
            with self.subTest(value=value), patch('builtins.input', return_value=value), \
                 patch('sys.stdout', new_callable=io.StringIO), \
                 patch('teleop_toolkit.hardware.XrSource',
                       return_value=SimpleNamespace(close=lambda: None)), \
                 patch('teleop_toolkit.gripper_startup.SessionRecorder',
                       side_effect=ReachedDeviceConstruction('accepted_before_sdk')) as recorder, \
                 patch('teleop_toolkit.gripper_startup.GripperWorker') as worker:
                with self.assertRaisesRegex(RuntimeError, 'accepted_before_sdk'):
                    run_gripper_startup(self.cold_config(), enable_motion=True)
                recorder.assert_called_once()
                worker.assert_not_called()

    def test_cold_entry_rejects_before_any_device_is_constructed(self):
        for value in INVALID:
            with self.subTest(value=value), patch('builtins.input', return_value=value), \
                 patch('sys.stdout', new_callable=io.StringIO), \
                 patch('teleop_toolkit.hardware.XrSource') as source, \
                 patch('teleop_toolkit.gripper_startup.SessionRecorder') as recorder, \
                 patch('teleop_toolkit.gripper_startup.GripperWorker') as worker:
                with self.assertRaisesRegex(RuntimeError, '未启用夹爪动作'):
                    run_gripper_startup(self.cold_config(), enable_motion=True)
                source.assert_not_called()
                recorder.assert_not_called()
                worker.assert_not_called()


if __name__ == '__main__':
    unittest.main()
