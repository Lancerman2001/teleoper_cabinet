"""Startup rejection must keep its cause and never act on an unready worker."""
import io
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import MagicMock, patch

from teleop_toolkit import hardware
from published_profile import simulated_full_profile
from teleop_toolkit.config import load_config
from teleop_toolkit.gripper_worker import GripperWorker, _usable_state
from teleop_toolkit.runtime import run_live
from teleop_toolkit.recording_paths import task_root
from test_full_function_limits import FullLoopRobot, VirtualClock
from test_gripper_cold_worker import FakeSDKDriver, ZERO, READY


class WorkerStub:
    def __init__(self, failure=None, close_failure=None):
        self.failure, self.close_failure = failure, close_failure
        self.cancel_holds, self.close_holds = [], []

    def start(self):
        if self.failure:
            raise self.failure
        return {'simulation': True, 'state': dict(READY),
                'bootstrap_phase': 'READY', 'tool_voltage_type': 2}

    def cancel_pending(self, *, hold):
        self.cancel_holds.append(hold)
        if self.failure:
            raise AssertionError('unready worker must not be cancelled')

    def poll(self):
        return []

    def close(self, *, hold):
        self.close_holds.append(hold)
        if self.close_failure:
            raise self.close_failure
        return []


class GripperStateGuidanceTests(unittest.TestCase):
    def test_complete_zero_state_is_rejected_with_explicit_initialization_command(self):
        with self.assertRaises(RuntimeError) as error:
            _usable_state(dict(ZERO))
        self.assertIn('./gripper_ab.sh --enable-motion', str(error.exception))
        self.assertIn('./full_test.sh', str(error.exception))

    def test_partial_malformed_or_faulty_state_cannot_be_treated_as_cold_ready(self):
        for state in ({'enable_state': 0, 'status': 0, 'error': 0},
                      dict(ZERO, error=4), dict(ZERO, actpos=100), dict(ZERO, mode=False)):
            with self.subTest(state=state), self.assertRaises(RuntimeError) as error:
                _usable_state(state)
            self.assertNotIn('./gripper_ab.sh', str(error.exception))
        ready = dict(READY)
        self.assertIs(_usable_state(ready), ready)


class GripperStartupFailureTests(unittest.TestCase):
    def exercise(self, worker, *, source_error=None):
        config = simulated_full_profile()
        robot = FullLoopRobot(VirtualClock(), config['robot'])
        source = MagicMock()
        if source_error:
            source.connect.side_effect = RuntimeError(source_error)
        episodes = MagicMock()
        episodes.status = {'state': 'IDLE', 'mode': 'rgb'}
        with tempfile.TemporaryDirectory() as directory:
            config['recording']['root'] = directory
            config['_config_path'] = str(Path(directory) / 'trial.yaml')
            caught = result = None
            with patch.object(hardware, 'RealManBackend', return_value=robot), \
                 patch.object(hardware, 'XrSource', return_value=source), \
                 patch('teleop_toolkit.runtime.GripperWorker', return_value=worker), \
                 patch('teleop_toolkit.episode_recording.EpisodeRecorder', return_value=episodes), \
                 patch('builtins.input', return_value='OK'), \
                 patch('sys.stdout', new_callable=io.StringIO):
                try:
                    result = run_live(config, enable_motion=True, seconds=.1)
                except RuntimeError as exc:
                    caught = str(exc)
            path = next(task_root(directory, config['recording'].get('task_name')).rglob('session-*'))
            metadata = json.loads((path / 'session.json').read_text())
            events = [json.loads(x) for x in (path / 'events.jsonl').read_text().splitlines()]
            consumed = json.loads(Path(config['_config_path'] + '.consumed.json').read_text())
        self.assertEqual(metadata['arm_tx'], 0)
        self.assertEqual(metadata['gripper_tx'], 0)
        self.assertEqual(metadata['stop_tx'], 0)
        self.assertEqual(metadata['rows'], 0)
        self.assertTrue(robot.closed)
        source.close.assert_called_once()
        self.assertEqual(consumed['phase'], 'finished')
        return caught, result, metadata, events, source

    def test_failed_start_preserves_primary_fault_without_cancelling_dead_worker(self):
        worker = WorkerStub(failure=RuntimeError('gripper readiness unavailable'))
        error, _, metadata, _, source = self.exercise(worker)
        self.assertIn('gripper readiness unavailable', error)
        self.assertNotIn('cancellation failed', error)
        self.assertEqual(metadata['result'], 'fault')
        self.assertEqual(worker.cancel_holds, [])
        self.assertEqual(worker.close_holds, [False])
        source.connect.assert_not_called()

    def test_interrupted_start_closes_without_hold_or_spurious_cleanup_fault(self):
        worker = WorkerStub(failure=KeyboardInterrupt())
        error, result, metadata, _, source = self.exercise(worker)
        self.assertIsNone(error)
        self.assertEqual(result['result'], 'operator_stop')
        self.assertEqual(metadata['result'], 'operator_stop')
        self.assertEqual(worker.cancel_holds, [])
        self.assertEqual(worker.close_holds, [False])
        source.connect.assert_not_called()

    def test_ready_worker_still_cancels_and_holds_if_later_startup_fails(self):
        worker = WorkerStub()
        error, _, metadata, _, _ = self.exercise(worker, source_error='XR startup failed')
        self.assertIn('XR startup failed', error)
        self.assertEqual(metadata['result'], 'fault')
        self.assertEqual(worker.cancel_holds, [True])
        self.assertEqual(worker.close_holds, [True])

    def test_real_close_error_is_still_reported_alongside_start_error(self):
        worker = WorkerStub(failure=RuntimeError('startup failed'),
                            close_failure=RuntimeError('disconnect failed'))
        error, _, metadata, _, _ = self.exercise(worker)
        self.assertIn('startup failed', error)
        self.assertIn('disconnect failed', error)
        self.assertEqual(metadata['result'], 'cleanup_fault')

    def test_spawned_zero_state_reproduces_rejection_with_no_device_writes(self):
        with tempfile.TemporaryDirectory() as directory:
            trace = Path(directory) / 'driver.jsonl'
            worker = GripperWorker({'ip': 'mock.invalid', 'trace_path': str(trace)},
                _driver_factory=FakeSDKDriver)
            self.addCleanup(worker.close, hold=False)
            error, _, metadata, _, source = self.exercise(worker)
            self.assertIn('./gripper_ab.sh --enable-motion', error)
            self.assertNotIn('cancellation failed', error)
            self.assertEqual(metadata['result'], 'fault')
            self.assertTrue(worker._closed)
            source.connect.assert_not_called()
            methods = [json.loads(x)['method'] for x in trace.read_text().splitlines()]
            self.assertEqual(methods, ['connect', 'disconnect'])


if __name__ == '__main__':
    unittest.main()
