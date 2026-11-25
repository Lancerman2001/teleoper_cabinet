"""Interactive task routing and rejection use temporary files and fake devices."""
from contextlib import ExitStack, redirect_stdout
from copy import deepcopy
from datetime import date
import io
import json
import os
from pathlib import Path
import shutil
import subprocess
import tempfile
import unittest
from unittest.mock import patch

import yaml

from published_profile import simulated_full_profile
from teleop_toolkit.config import load_config
from teleop_toolkit.recording import SessionRecorder
from teleop_toolkit.runtime import run_live
from teleop_toolkit.task_menu import select_recording_task


EXPECTED = (
    ('1', '开门操作', 'open_door'), ('2', '关门操作', 'close_door'),
    ('3', '向左旋钮', 'left_knob'), ('4', '旋钮左回正', 'left2center'),
    ('5', '向右旋钮', 'right_knob'), ('6', '旋钮右回正', 'right2center'),
    ('7', '向上合闸', 'up2close'), ('8', '向下拉闸', 'down2open'),
    ('9', '按按钮', 'button'), ('0', '其他', 'default'),
)


class DeviceBoundary(RuntimeError):
    pass


class TaskMenuTests(unittest.TestCase):
    def live_config(self):
        config = load_config()
        config['safety'].update(axes_confirmed=True, emergency_stop_confirmed=True,
            workspace={axis: {'min': -1., 'max': 1.} for axis in 'xyz'})
        return config

    def test_all_ten_numbers_save_under_the_requested_task_with_selected_labels(self):
        with tempfile.TemporaryDirectory() as temporary:
            config = self.live_config()
            config['recording']['root'] = temporary
            before = deepcopy(config)
            for number, label, folder in EXPECTED:
                with self.subTest(number=number), patch('builtins.input', return_value=number), \
                     redirect_stdout(io.StringIO()):
                    selected = select_recording_task(config)
                    self.assertEqual(selected['recording']['task_name'], folder)
                    self.assertEqual(selected['recording']['task_label'], label)
                    self.assertEqual(selected['recording']['task_number'], int(number))
                    self.assertEqual(config, before)
                    for section in ('robot', 'control', 'safety', 'alignment'):
                        self.assertEqual(selected[section], before[section])
                    recorder = SessionRecorder(temporary, {'config': selected}, task_name=folder)
                    recorder.close(result='completed')
                    metadata = json.loads((recorder.path / 'session.json').read_text())
                    day = date.fromisoformat(metadata['recording_date']).strftime('%m%d')
                    self.assertEqual(recorder.path.parent, Path(temporary) / folder / day)
                    self.assertEqual(metadata['task_name'], folder)
                    self.assertEqual(metadata['config']['recording']['task_label'], label)

    def test_menu_lists_one_task_per_line_and_accepts_surrounding_spaces(self):
        console = io.StringIO()
        with patch('builtins.input', return_value=' 1 ') as request, redirect_stdout(console):
            selected = select_recording_task(self.live_config())
        expected = ['请选择你要执行的任务：'] + [f'{n}、{label}' for n, label, _ in EXPECTED]
        self.assertEqual(console.getvalue().splitlines()[:11], expected)
        request.assert_called_once_with('请输入任务编号（0~9）：')
        self.assertEqual(selected['recording']['task_name'], 'open_door')

    def test_bad_number_empty_multidigit_and_text_exit_without_fallback(self):
        for value in ('', ' ', '10', '11', '99', '-1', '+1', '01', '00', '1.0', '1 2', 'OK', 'a', '１'):
            with self.subTest(value=value), patch('builtins.input', return_value=value), \
                 redirect_stdout(io.StringIO()):
                with self.assertRaisesRegex(RuntimeError, '任务编号无效'):
                    select_recording_task(self.live_config())

    def test_ok_then_task_selection_happen_before_any_device_or_run_authority(self):
        trace = []
        console = io.StringIO()
        answers = iter(('ok', '1'))
        def answer(prompt):
            trace.append(prompt)
            if len(trace) == 1:
                self.assertNotIn('请选择你要执行的任务：', console.getvalue())
            print(prompt, end='')
            return next(answers)
        with ExitStack() as stack:
            stack.enter_context(redirect_stdout(console))
            request = stack.enter_context(patch('builtins.input', side_effect=answer))
            backend = stack.enter_context(patch('teleop_toolkit.hardware.RealManBackend',
                side_effect=DeviceBoundary('offline construction boundary')))
            source = stack.enter_context(patch('teleop_toolkit.hardware.XrSource'))
            authority = stack.enter_context(patch('teleop_toolkit.runtime.OneShotRun'))
            worker = stack.enter_context(patch('teleop_toolkit.runtime.GripperWorker'))
            recorder = stack.enter_context(patch('teleop_toolkit.runtime.SessionRecorder'))
            with self.assertRaises(DeviceBoundary):
                run_live(self.live_config(), enable_motion=True, task_menu=True)
        self.assertEqual(request.call_count, 2)
        self.assertIn('输入 OK', trace[0])
        self.assertIn('任务编号', trace[1])
        self.assertLess(console.getvalue().index('输入 OK'), console.getvalue().index('请选择你要执行的任务：'))
        self.assertIn('已选择：1、开门操作', console.getvalue())
        backend.assert_called_once()
        for mock in (source, authority, worker, recorder):
            mock.assert_not_called()

    def test_invalid_task_eof_and_interrupt_do_not_construct_any_device(self):
        for second in ('10', '01', '', 'other', EOFError(), KeyboardInterrupt()):
            error = KeyboardInterrupt if isinstance(second, KeyboardInterrupt) else RuntimeError
            with self.subTest(second=second), ExitStack() as stack:
                stack.enter_context(redirect_stdout(io.StringIO()))
                request = stack.enter_context(patch('builtins.input', side_effect=['OK', second]))
                resources = [stack.enter_context(patch(target)) for target in (
                    'teleop_toolkit.hardware.RealManBackend', 'teleop_toolkit.hardware.XrSource',
                    'teleop_toolkit.runtime.OneShotRun', 'teleop_toolkit.runtime.GripperWorker',
                    'teleop_toolkit.runtime.SessionRecorder')]
                with self.assertRaises(error):
                    run_live(self.live_config(), enable_motion=True, task_menu=True)
                self.assertEqual(request.call_count, 2)
                for resource in resources:
                    resource.assert_not_called()

    def test_declining_ok_does_not_show_menu_or_connect(self):
        console = io.StringIO()
        with patch('builtins.input', side_effect=['no', '1']) as request, \
             patch('teleop_toolkit.hardware.RealManBackend') as backend, \
             patch('teleop_toolkit.hardware.XrSource') as source, redirect_stdout(console):
            with self.assertRaisesRegex(RuntimeError, '未启用运动'):
                run_live(self.live_config(), enable_motion=True, task_menu=True)
        request.assert_called_once()
        backend.assert_not_called()
        source.assert_not_called()
        self.assertNotIn('请选择你要执行的任务：', console.getvalue())

    def test_full_shell_asks_menu_logs_selection_and_propagates_invalid_input_exit(self):
        project = Path(__file__).resolve().parents[2]
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            toolkit = root / 'toolkit'
            toolkit.mkdir()
            (toolkit / 'teleop_toolkit').symlink_to(project / 'toolkit/teleop_toolkit', target_is_directory=True)
            (toolkit / '.deps').symlink_to(project / 'toolkit/.deps', target_is_directory=True)
            shutil.copy2(project / 'full_test.sh', root / 'full_test.sh')
            runner = root / 'run_in_env.sh'
            runner.write_text('#!/bin/sh\nexec "$@"\n')
            runner.chmod(0o755)
            # Child interpreters cannot construct devices, even if a regression
            # accidentally passes a rejected task selection to the live code.
            (toolkit / 'sitecustomize.py').write_text('''
from pathlib import Path
import os
from unittest.mock import patch
def blocked_device(*args, **kwargs):
    Path(os.environ['TELEOP_TEST_DEVICE_BOUNDARY']).write_text('device constructor reached')
    raise RuntimeError('OFFLINE_DEVICE_BOUNDARY')
guards = [
    patch('teleop_toolkit.hardware.RealManBackend', side_effect=blocked_device),
    patch('teleop_toolkit.hardware.XrSource', side_effect=AssertionError('No physical XR permitted')),
    patch('teleop_toolkit.runtime.GripperWorker', side_effect=AssertionError('No physical gripper permitted')),
    patch('xrobotoolkit_sdk.init', side_effect=AssertionError('No physical XR permitted')),
    patch('Robotic_Arm.rm_robot_interface.RoboticArm.rm_create_robot_arm', side_effect=AssertionError('No physical robot permitted')),
]
for guard in guards:
    guard.start()
''')
            config = simulated_full_profile()
            config.pop('_config_path', None)
            config['recording']['root'] = str(root / 'data')
            template = root / 'template.yaml'
            template.write_text(yaml.safe_dump(config, allow_unicode=True))
            boundary = root / 'device-boundary.txt'
            environment = dict(os.environ, PYTHONDONTWRITEBYTECODE='1',
                               TELEOP_TEST_DEVICE_BOUNDARY=str(boundary))
            for text, expected, menu, reaches_device in (
                ('no\n', '未启用运动', False, False),
                ('ok\n10\n', '任务编号无效', True, False),
                ('OK\n01\n', '任务编号无效', True, False),
                ('ok\n1\n', 'OFFLINE_DEVICE_BOUNDARY', True, True),
            ):
                with self.subTest(input=text):
                    result = subprocess.run(['bash', str(root / 'full_test.sh'), '--template', str(template),
                        '--output-dir', str(root / 'runs')], input=text, text=True, capture_output=True,
                        timeout=15, env=environment, cwd=root)
                    self.assertEqual(result.returncode, 1, result.stdout + result.stderr)
                    self.assertIn(expected, result.stdout)
                    self.assertEqual('请选择你要执行的任务：' in result.stdout, menu)
                    self.assertEqual(boundary.exists(), reaches_device)
                    self.assertFalse(list((root / 'runs').glob('*.consumed.json')))
                    self.assertFalse((root / 'data').exists())
                    if reaches_device:
                        self.assertIn('已选择：1、开门操作', result.stdout)
                        self.assertIn(str(root / 'data/open_door'), result.stdout)
            logs = list((root / 'logs').glob('full-test-*.log'))
            self.assertEqual(len(logs), 4)
            self.assertTrue(any('已选择：1、开门操作' in path.read_text() for path in logs))


if __name__ == '__main__':
    unittest.main()
