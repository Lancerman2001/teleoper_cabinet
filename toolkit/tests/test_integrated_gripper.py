"""Integrated initialization uses fake peripherals and never a real SDK."""
from copy import deepcopy
import io
import json
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import MagicMock, patch

import numpy as np

from teleop_toolkit import hardware
from teleop_toolkit.config import validate_config
from teleop_toolkit.gripper_startup import wait_for_teleop_gripper
from teleop_toolkit.runtime import run_live
from test_full_function_limits import FullLoopRobot, VirtualClock, full_profile
from test_gripper_startup_runtime import Worker, Source, READY, UNKNOWN


class Recorder:
    def __init__(self):
        self.metadata, self.events = {}, []

    def event(self, row, *args):
        self.events.append(deepcopy(row))


class IntegratedPreparationTests(unittest.TestCase):
    def exercise(self, *, phase='WAIT_INIT_A', a=(), b=(), fail=False,
                 source_type=Source, metadata=None):
        clock = VirtualClock()
        worker = Worker(clock, phase=phase, fail=fail)
        source, recorder = source_type(a=a, b=b), Recorder()
        counters = dict(arm_tx=0, arm_attempts=0, gripper_tx=0, gripper_attempts=0)
        config = full_profile()
        error = None
        with patch('teleop_toolkit.gripper_startup.time.monotonic', side_effect=clock.monotonic), \
                patch('teleop_toolkit.gripper_startup.time.monotonic_ns', side_effect=clock.monotonic_ns), \
                patch('teleop_toolkit.gripper_startup.time.sleep', side_effect=clock.sleep), \
                patch('sys.stdout', new_callable=io.StringIO), \
                patch('builtins.input', side_effect=AssertionError('no second OK prompt')):
            try:
                wait_for_teleop_gripper(worker, worker.metadata() if metadata is None else metadata,
                    source, recorder, counters, config, seconds=.8)
            except BaseException as exc:
                error = exc
        self.assertEqual(counters['arm_tx'] + counters['arm_attempts'], 0)
        return SimpleNamespace(worker=worker, source=source, recorder=recorder,
                               counters=counters, error=error)

    def test_ready_gripper_passes_without_button_reads_or_writes(self):
        trial = self.exercise(phase='READY')
        self.assertIsNone(trial.error)
        self.assertEqual(trial.source.i, 0)
        self.assertEqual(trial.worker.calls, [])
        self.assertEqual(trial.counters['gripper_tx'], 0)
        self.assertEqual(trial.recorder.metadata['gripper_startup']['result'], 'ready')

    def test_uninitialized_gripper_waits_without_automatic_initialization(self):
        trial = self.exercise()
        self.assertIsInstance(trial.error, TimeoutError)
        self.assertEqual(trial.worker.calls, [])
        self.assertEqual(trial.recorder.metadata['gripper_startup']['result'], 'fault')

    def test_fresh_a_initializes_inside_teleop_and_other_controls_do_not_move_arm(self):
        # Source deliberately holds right Grip/Trigger throughout this phase.
        trial = self.exercise(a=(3, 4, 5, 6, 7, 8))
        self.assertIsNone(trial.error)
        self.assertEqual(trial.worker.calls, [('bootstrap', 1000)])
        self.assertEqual(trial.counters['gripper_init_open_tx'], 1)
        self.assertEqual(trial.recorder.metadata['gripper_startup']['phase'], 'READY')

    def test_held_a_at_connection_is_ignored_until_release_and_new_press(self):
        trial = self.exercise(a=(1, 2, 3, 4, 8))
        self.assertIsNone(trial.error)
        self.assertEqual(trial.worker.calls, [('bootstrap', 1000)])
        presses = [e for e in trial.recorder.events if e['event'] == 'gripper_startup_button']
        self.assertEqual(len(presses), 1)

    def test_power_off_needs_two_separate_a_presses(self):
        trial = self.exercise(phase='POWER_OFF', a=(3, 4, 5, 6, 7, 8, 10))
        self.assertIsNone(trial.error)
        self.assertEqual(trial.worker.calls, [('bootstrap', 1000), ('bootstrap', 1000)])
        self.assertEqual(trial.counters['tool_power_tx'], 1)
        self.assertEqual(trial.counters['gripper_init_open_tx'], 1)

    def test_single_held_a_restores_power_without_delayed_opening(self):
        trial = self.exercise(phase='POWER_OFF', a=range(3, 80))
        self.assertIsInstance(trial.error, TimeoutError)
        self.assertEqual(trial.worker.calls, [('bootstrap', 1000)])
        self.assertEqual(trial.counters['tool_power_tx'], 1)
        self.assertEqual(trial.counters.get('gripper_init_open_tx', 0), 0)

    def test_b_cannot_close_before_initialization(self):
        trial = self.exercise(b=(3, 8, 12))
        self.assertIsInstance(trial.error, TimeoutError)
        self.assertEqual(trial.worker.calls, [])

    def test_bootstrap_fault_keeps_arm_blocked(self):
        trial = self.exercise(a=(3,), fail=True)
        self.assertIsInstance(trial.error, RuntimeError)
        self.assertIn('synthetic SDK failure', str(trial.error))
        self.assertEqual(trial.recorder.metadata['gripper_startup']['result'], 'fault')

    def test_false_ready_zero_cache_and_bad_voltage_are_rejected(self):
        for metadata in (dict(bootstrap_phase='READY', tool_voltage_type=2, state=UNKNOWN.copy()),
                         dict(bootstrap_phase='READY', tool_voltage_type=0, state=READY.copy()),
                         dict(bootstrap_phase='READY', tool_voltage_type=3, state=READY.copy())):
            with self.subTest(metadata=metadata):
                trial = self.exercise(metadata=metadata)
                self.assertIsInstance(trial.error, RuntimeError)
                self.assertEqual(trial.worker.calls, [])

    def test_preparation_cannot_be_entered_after_arm_commands(self):
        with self.assertRaises(PermissionError):
            wait_for_teleop_gripper(None, {}, None, None, {'arm_attempts': 1}, full_profile())

    def test_configuration_rejects_disabled_claw_or_non_boolean_option(self):
        config = full_profile()
        config['control']['gripper_startup_in_teleop'] = True
        validate_config(config, motion=True)
        config['control']['gripper_enabled'] = False
        with self.assertRaisesRegex(ValueError, 'gripper_startup_in_teleop'):
            validate_config(config)
        config['control']['gripper_enabled'] = True
        for value in (1, 'true', None):
            config['control']['gripper_startup_in_teleop'] = value
            with self.subTest(value=value), self.assertRaisesRegex(ValueError, 'gripper_startup_in_teleop'):
                validate_config(config)


class RuntimeSource:
    def __init__(self, clock, *, cancel=False, a_hold_until=3):
        self.clock, self.cancel, self.a_hold_until = clock, cancel, a_hold_until
        self.i, self.closed, self.connect_count = 0, False, 0

    def connect(self):
        self.connect_count += 1

    def read(self):
        self.i += 1
        if self.cancel and self.i == 3:
            raise KeyboardInterrupt()
        return hardware.XRFrame(self.i*20_000_000,
            np.r_[[.2 + max(0, self.i-14)*.0001, .5, -.3], 0., 0., 0., 1.],
            float(self.i <= 6 or 14 <= self.i < 22),
            float(self.i <= 6 or self.i == 12), right_a=3 <= self.i <= self.a_hold_until)

    def read_motion_controls(self):
        return dict(valid=True, timestamp_ns=self.i*20_000_000, pc_read_ns=self.clock.monotonic_ns(),
                    right_axis=(0., 0.), left_axis=(0., 0.), left_y=False)

    def read_left_controls(self):
        return dict(valid=True, timestamp_ns=self.i*20_000_000, pc_read_ns=self.clock.monotonic_ns(),
                    grip=0., trigger=0., x=False, y=False)

    def close(self):
        self.closed = True


class IntegratedLiveFlowTests(unittest.TestCase):
    def exercise(self, *, phase='WAIT_INIT_A', cancel=False, a_hold_until=3, fail=False):
        config, clock = full_profile(), VirtualClock()
        config['control']['gripper_startup_in_teleop'] = True
        robot, source = FullLoopRobot(clock, config['robot']), RuntimeSource(clock, cancel=cancel,
                                                                          a_hold_until=a_hold_until)
        worker = Worker(clock, phase=phase, fail=fail)
        episodes = MagicMock()
        episodes.status = dict(state='IDLE', mode='rgb')
        with tempfile.TemporaryDirectory() as directory:
            config['recording']['root'] = directory
            config['_config_path'] = str(Path(directory)/'trial.yaml')
            with patch.object(hardware, 'RealManBackend', return_value=robot), \
                    patch.object(hardware, 'XrSource', return_value=source), \
                    patch('teleop_toolkit.runtime.GripperWorker', return_value=worker) as factory, \
                    patch('teleop_toolkit.episode_recording.EpisodeRecorder', return_value=episodes), \
                    patch('builtins.input', return_value='OK') as confirmation, \
                    patch('sys.stdout', new_callable=io.StringIO), \
                    patch('teleop_toolkit.runtime.time.monotonic', side_effect=clock.monotonic), \
                    patch('teleop_toolkit.runtime.time.monotonic_ns', side_effect=clock.monotonic_ns), \
                    patch('teleop_toolkit.runtime.time.sleep', side_effect=clock.sleep):
                result, error = None, None
                try:
                    result = run_live(config, enable_motion=True, seconds=.8)
                except RuntimeError as exc:
                    error = str(exc)
            session = next(Path(directory).glob('session-*'))
            metadata = json.loads((session/'session.json').read_text())
        self.assertEqual(factory.call_count, 1)
        self.assertTrue(factory.call_args.args[0]['gripper_cold_start'])
        self.assertNotIn('gripper_cold_start', config['robot'])
        self.assertEqual(confirmation.call_count, 1)
        self.assertEqual(source.connect_count, 1)
        self.assertTrue(robot.closed and source.closed and worker.closed)
        return SimpleNamespace(result=result, metadata=metadata, worker=worker, robot=robot, error=error)

    def test_same_worker_continues_and_arm_starts_only_after_ready(self):
        trial = self.exercise()
        self.assertIsNone(trial.error)
        self.assertEqual(trial.worker.calls, [('bootstrap', 1000)])
        phase = trial.metadata['gripper_startup']
        self.assertEqual(phase['result'], 'ready')
        self.assertGreater(trial.result['arm_tx'], 0)
        self.assertTrue(all(t >= phase['finished_monotonic_ns'] for t in trial.robot.sent_times))
        self.assertEqual(trial.metadata['gripper_init_open_tx'], 1)

    def test_already_ready_does_not_open_again(self):
        trial = self.exercise(phase='READY')
        self.assertIsNone(trial.error)
        self.assertNotIn(('bootstrap', 1000), trial.worker.calls)
        self.assertEqual(trial.metadata['gripper_startup']['result'], 'ready')

    def test_ctrl_c_during_preparation_exits_with_no_arm_or_jaw_commands(self):
        trial = self.exercise(cancel=True)
        self.assertIsNone(trial.error)
        self.assertEqual(trial.result['result'], 'operator_stop')
        self.assertEqual(trial.result['arm_tx'] + trial.result['stop_tx'] + trial.result['gripper_tx'], 0)
        self.assertEqual(trial.worker.calls, [])
        self.assertEqual(trial.metadata['gripper_startup']['result'], 'operator_stop')

    def test_initialization_a_held_into_live_mode_cannot_open_again(self):
        trial = self.exercise(a_hold_until=10)
        self.assertIsNone(trial.error)
        self.assertEqual(trial.worker.calls, [('bootstrap', 1000)])
        self.assertGreater(trial.result['arm_tx'], 0)
        self.assertEqual(trial.metadata['gripper_init_open_tx'], 1)

    def test_initialization_fault_cleans_up_without_arm_commands(self):
        trial = self.exercise(fail=True)
        self.assertIn('synthetic SDK failure', trial.error)
        self.assertEqual(trial.metadata['arm_tx'] + trial.metadata['stop_tx'], 0)
        self.assertEqual(trial.metadata['gripper_startup']['result'], 'fault')


if __name__ == '__main__':
    unittest.main()
