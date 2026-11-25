"""Paired speed experiments through the live loop, with all device IO fake."""
import io
import json
from copy import deepcopy
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import MagicMock, patch

import numpy as np

from teleop_toolkit import hardware
from teleop_toolkit.math3d import matrix_to_quat
from teleop_toolkit.runtime import run_live
from teleop_toolkit.recording_paths import task_root
from test_full_function_limits import FullLoopRobot, VirtualClock
from test_speed_experiment import experiment_profile


class ExperimentSource:
    def __init__(self, config, clock):
        self.clock = clock
        self.i = 0
        self.closed = False
        self.q = matrix_to_quat(np.asarray(config['alignment']['tool_axes_in_controller']).T)

    def connect(self):
        pass

    def read(self):
        self.i += 1
        grip = 5 <= self.i < 10 or 30 <= self.i < 40 or 53 <= self.i < 60
        offset = max(0, min(self.i, 9) - 5) * .003
        if 54 <= self.i < 60:
            offset += (self.i - 53) * .01
        return SimpleNamespace(timestamp_ns=self.i * 20_000_000,
            right_pose=np.r_[[.2 + offset, .5, -.3], self.q[1:], self.q[0]],
            right_grip=float(grip), right_trigger=float(self.i in (3, 51)),
            right_a=False, right_b=False)

    def read_motion_controls(self):
        return dict(valid=True, timestamp_ns=self.i * 20_000_000,
            pc_read_ns=self.clock.monotonic_ns(), right_axis=(0., float(31 <= self.i < 40)),
            left_axis=(0., 0.), left_y=self.i in (4, 28, 50))

    def read_left_controls(self):
        return dict(valid=True, timestamp_ns=self.i * 20_000_000,
            pc_read_ns=self.clock.monotonic_ns(), grip=0., trigger=0., x=False, y=False)

    def close(self):
        self.closed = True


class ExperimentRobot(FullLoopRobot):
    def __init__(self, clock, config, slow_stop=False, slow_stop_s=1.6):
        super().__init__(clock, config)
        self.slow_stop = slow_stop
        self.slow_stop_s = slow_stop_s
        self.first_stop_s = None

    def stop(self):
        result = super().stop()
        if self.first_stop_s is None:
            self.first_stop_s = self.clock.monotonic()
        return result

    def read(self, now_ns=None):
        if (self.slow_stop and self.first_stop_s is not None
                and self.clock.monotonic() - self.first_stop_s < self.slow_stop_s):
            self.joint_deg[5] += .006
        return super().read(now_ns)


class SpeedExperimentRuntimeTests(unittest.TestCase):
    def exercise(self, *, slow_stop=False, slow_stop_s=1.6,
                 budget=60, unlimited=False, seconds=1.7,
                 startup_check=None, profile=None):
        config = experiment_profile() if profile is None else deepcopy(profile)
        if startup_check is not None:
            config['control']['verify_stop_before_speedup'] = startup_check
        config['control']['motion_budget_s'] = None if unlimited else budget
        config['control']['unlimited_motion_budget'] = unlimited
        clock = VirtualClock()
        robot = ExperimentRobot(clock, config['robot'], slow_stop, slow_stop_s)
        robot.stop_confirmation_timeout_s = float(config['safety']['stop_confirmation_timeout_s'])
        source = ExperimentSource(config, clock)
        worker = MagicMock()
        worker.start.return_value = {
            'simulation': True, 'bootstrap_phase': 'READY', 'tool_voltage_type': 2,
            'state': dict(enable_state=1, status=1, error=0, mode=1,
                          current_force=24, temperature=30, actpos=1000),
        }
        worker.poll.return_value = worker.close.return_value = []
        episodes = MagicMock()
        episodes.status = {'state': 'IDLE', 'mode': 'rgb'}
        with tempfile.TemporaryDirectory() as directory:
            config['recording']['root'] = directory
            config['_config_path'] = str(Path(directory) / 'trial.yaml')
            error = None
            with patch.object(hardware, 'RealManBackend', return_value=robot), \
                 patch.object(hardware, 'XrSource', return_value=source), \
                 patch('teleop_toolkit.runtime.GripperWorker', return_value=worker), \
                 patch('teleop_toolkit.episode_recording.EpisodeRecorder', return_value=episodes), \
                 patch('builtins.input', return_value='OK'), \
                 patch('sys.stdout', new_callable=io.StringIO) as output, \
                 patch('teleop_toolkit.runtime.time.monotonic', side_effect=clock.monotonic), \
                 patch('teleop_toolkit.runtime.time.monotonic_ns', side_effect=clock.monotonic_ns), \
                 patch('teleop_toolkit.runtime.time.sleep', side_effect=clock.sleep):
                try:
                    run_live(config, enable_motion=True, seconds=seconds)
                except RuntimeError as exc:
                    error = str(exc)
            session = next(task_root(directory, config['recording'].get('task_name')).rglob('session-*'))
            metadata = json.loads((session / 'session.json').read_text())
            events = [json.loads(row) for row in (session / 'events.jsonl').read_text().splitlines()]
            rows = [json.loads(row) for row in (session / 'states.jsonl').read_text().splitlines()]
        return SimpleNamespace(error=error, console=output.getvalue(), metadata=metadata,
                               events=events, rows=rows, robot=robot, source=source)

    def test_pass_unlocks_fine_and_coarse_only_after_fresh_release(self):
        trial = self.exercise()
        self.assertIsNone(trial.error, trial.console)
        self.assertEqual(trial.metadata['result'], 'duration_limit')
        passed = next(e for e in trial.events if e['event'] == 'speedup_stop_check_passed')
        enabled = next(e for e in trial.events if e['event'] == 'speedup_rates_enabled')
        self.assertLess(passed['pc_monotonic_ns'], enabled['pc_monotonic_ns'])
        ignored = [e for e in trial.events if e.get('reason') == 'speedup_stop_check_required']
        self.assertTrue(ignored)
        fine = [r for r in trial.rows if r.get('control_mode') == 'fine' and r.get('command_pose')]
        self.assertTrue(fine, trial.console)
        self.assertTrue(all(r['pc_monotonic_ns'] > enabled['pc_monotonic_ns'] for r in fine))
        self.assertTrue(trial.robot.closed and trial.source.closed)
        self.assertEqual(trial.metadata['gripper_tx'], 0)

    def test_slow_confirmed_stop_ends_trial_without_high_targets(self):
        trial = self.exercise(slow_stop=True, seconds=2.3)
        self.assertIn('Speed experiment stop check failed: stop_too_slow', trial.error or '', trial.console)
        self.assertTrue(any(e['event'] == 'stop_confirmed' for e in trial.events))
        self.assertTrue(any(e['event'] == 'speedup_stop_check_failed' for e in trial.events))
        self.assertFalse(any(e['event'] == 'speedup_rates_enabled' for e in trial.events))
        self.assertFalse(any(r.get('control_mode') == 'fine' for r in trial.rows))
        self.assertTrue(trial.robot.closed and trial.source.closed)

    def test_confirmed_stop_after_one_second_can_pass_the_new_startup_gate(self):
        trial = self.exercise(slow_stop=True, slow_stop_s=1.1)
        self.assertIsNone(trial.error, trial.console)
        event = next(e for e in trial.events if e['event'] == 'speedup_stop_check_passed')
        self.assertGreater(event['stop_elapsed_ms'], 1000.)
        self.assertLessEqual(event['stop_elapsed_ms'], 1500.)
        self.assertEqual(trial.metadata['speedup_stop_max_elapsed_ms'], 1500.)
        self.assertIn('停稳须≤1.5秒', trial.console)

    def test_global_budget_cannot_be_reset_by_mode_or_grip_changes(self):
        trial = self.exercise(budget=.5)
        self.assertIsNone(trial.error, trial.console)
        deadline = trial.metadata['motion_budget_deadline_ns']
        self.assertTrue(trial.metadata['motion_budget_exhausted'])
        self.assertTrue(all(t < deadline for t in trial.robot.sent_times))
        self.assertEqual(sum(e['event'] == 'motion_budget_started' for e in trial.events), 1)


if __name__ == '__main__':
    unittest.main()
