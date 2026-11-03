"""Full live-loop stop verification with a virtual clock and synthetic devices."""
from copy import deepcopy
import io
import json
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import numpy as np
import yaml

from teleop_toolkit.config import load_config
from teleop_toolkit.math3d import matrix_to_quat
from teleop_toolkit.runtime import run_live
from teleop_toolkit.simulation import SimulatedRobot


class Clock:
    def __init__(self):
        self.now = 100.0

    def monotonic(self):
        return self.now

    def monotonic_ns(self):
        return round(self.now * 1e9)

    def sleep(self, seconds):
        self.now += max(0, seconds)


class Source:
    def __init__(self, config, clock, trace, *, release_at=9):
        self.clock, self.trace = clock, trace
        self.release_at = release_at
        self.i = 0
        self.closed = False
        self.q = matrix_to_quat(np.asarray(config['alignment']['tool_axes_in_controller']).T)

    def connect(self):
        self.trace.append(('xr_connect', self.i, self.clock.monotonic_ns()))

    def read(self):
        self.i += 1
        self.trace.append(('xr_read', self.i, self.clock.monotonic_ns()))
        return SimpleNamespace(timestamp_ns=self.i * 20_000_000,
            right_pose=np.r_[[.2 + max(0, self.i - 5) * .001, .5, -.3],
                             self.q[1:], self.q[0]],
            right_grip=float(self.i >= 5 and self.i not in (
                self.release_at if isinstance(self.release_at, tuple) else (self.release_at,))),
            right_trigger=float(self.i == 3), right_a=False, right_b=False)

    def close(self):
        self.closed = True
        self.trace.append(('xr_close', self.i, self.clock.monotonic_ns()))


class Robot(SimulatedRobot):
    def __init__(self, config, clock, trace, source, *, motion=True,
                 drift_after_first_stop=False, ik_failure_at=None):
        super().__init__(motion_enabled=motion)
        self.config, self.clock, self.trace, self.source = config, clock, trace, source
        self.drift_after_first_stop = drift_after_first_stop
        self.ik_failure_at = ik_failure_at
        self.coasting = False
        self.connect_count = 0

    def connect(self):
        self.connect_count += 1
        self.trace.append(('robot_connect', self.source.i, self.clock.monotonic_ns()))
        return super().connect()

    def read(self, now_ns=None):
        if self.coasting:
            # More than 0.02deg variation over every 120ms window. The retry
            # stop in finally succeeds, allowing a clean fault-path teardown.
            self.joint_deg[0] += .03
        self.force_no_solution = self.source.i == self.ik_failure_at
        self.trace.append(('robot_read', self.source.i, self.clock.monotonic_ns()))
        return super().read(self.clock.monotonic_ns())

    def send_joint(self, joints):
        self.trace.append(('arm_target', self.source.i, self.clock.monotonic_ns()))
        super().send_joint(joints)

    def resume_arm_motion(self, confirmation):
        self.trace.append(('arm_resume', self.source.i, self.clock.monotonic_ns()))
        self.last_resume_confirmation = confirmation

    def stop(self):
        self.trace.append(('arm_stop', self.source.i, self.clock.monotonic_ns()))
        super().stop()
        self.coasting = self.drift_after_first_stop and self.stop_count == 1

    def stop_all(self):
        self.stop()

    def close(self):
        self.trace.append(('robot_close', self.source.i, self.clock.monotonic_ns()))
        super().close()


class GripStopRuntimeTests(unittest.TestCase):
    def exercise(self, *, motion=True, release_at=9, duration=.8,
                 drift=False, ik_failure_at=None, one_shot=False, speedup=False):
        config = deepcopy(load_config())
        config['robot']['stop_mode'] = 'quick'
        config['control'].update(trial_mode=True, arm_enabled=True, gripper_enabled=False,
            scale_factor=.8, motion_budget_s=60, verify_grip_stop=True)
        config['safety'].update(axes_confirmed=False, emergency_stop_confirmed=True,
            intent_policy='bounded', command_workspace_margin_m=0,
            max_linear_speed_m_s=.02, max_angular_speed_deg_s=6,
            max_joint_velocity_deg_s=8, max_joint_step_deg=.16,
            workspace={'x': {'min': .3, 'max': .4},
                       'y': {'min': -.05, 'max': .05},
                       'z': {'min': .3, 'max': .4}})
        if speedup:
            config['robot']['stop_hold_current_joint'] = False
            config['control'].update(one_shot_speedup_trial=True, verify_stop_before_speedup=True)
            config['safety'].update(max_linear_speed_m_s=.04, max_angular_speed_deg_s=12,
                max_joint_velocity_deg_s=16, max_joint_step_deg=.32)
        clock, trace = Clock(), []
        source = Source(config, clock, trace, release_at=release_at)
        robot = Robot(config['robot'], clock, trace, source, motion=motion,
                      drift_after_first_stop=drift, ik_failure_at=ik_failure_at)
        hardware = SimpleNamespace(InputUnavailable=ValueError,
            RealManBackend=lambda robot_config, motion_enabled, **kwargs: robot, XrSource=lambda: source)
        result = error = marker = normal_unchanged = None
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            config['recording']['root'] = str(root / 'data')
            if one_shot:
                normal = root / 'normal.yaml'
                normal_config = deepcopy(config)
                normal_config.pop('_config_path', None)
                normal_config['control'].pop('one_shot_speedup_trial', None)
                normal_config['control'].pop('verify_stop_before_speedup', None)
                if speedup:
                    normal_config['safety'].update(max_linear_speed_m_s=.02,
                        max_angular_speed_deg_s=6, max_joint_velocity_deg_s=8,
                        max_joint_step_deg=.16)
                normal.write_text(yaml.safe_dump(normal_config))
                normal_bytes = normal.read_bytes()
                temporary = root / 'free-once.yaml'
                config['control'].update(one_shot_free_workspace=True, scale_factor=1.0,
                    one_shot_restore_config=str(normal))
                config['safety']['workspace'] = {
                    axis: {'min': None, 'max': None} for axis in 'xyz'}
                file_config = deepcopy(config)
                file_config.pop('_config_path', None)
                temporary.write_text(yaml.safe_dump(file_config))
                config['_config_path'] = str(temporary)
            with patch.dict('sys.modules', {'teleop_toolkit.hardware': hardware}), \
                 patch('builtins.input', return_value='OK'), \
                 patch('sys.stdout', new_callable=io.StringIO), \
                 patch('teleop_toolkit.runtime.time.monotonic', side_effect=clock.monotonic), \
                 patch('teleop_toolkit.runtime.time.monotonic_ns', side_effect=clock.monotonic_ns), \
                 patch('teleop_toolkit.runtime.time.sleep', side_effect=clock.sleep), \
                 patch('teleop_toolkit.runtime.GripperWorker') as worker_type:
                try:
                    result = run_live(config, enable_motion=motion, seconds=duration)
                except RuntimeError as exc:
                    error = str(exc)
                worker_type.assert_not_called()
            path = next((root / 'data').glob('session-*'))
            metadata = json.loads((path / 'session.json').read_text())
            rows = [json.loads(line) for line in (path / 'states.jsonl').read_text().splitlines()]
            events = [json.loads(line) for line in (path / 'events.jsonl').read_text().splitlines()]
            if one_shot:
                marker = json.loads(temporary.with_name(temporary.name + '.consumed.json').read_text())
                normal_unchanged = normal.read_bytes() == normal_bytes
        return SimpleNamespace(result=result, error=error, metadata=metadata, rows=rows,
            events=events, source=source, robot=robot, trace=trace, marker=marker,
            normal_unchanged=normal_unchanged)

    def test_release_sends_stop_before_next_robot_feedback_read(self):
        trial = self.exercise()
        self.assertIsNone(trial.error)
        release = next(i for i, call in enumerate(trial.trace)
                       if call[0] == 'xr_read' and call[1] == 9)
        next_operations = trial.trace[release + 1:]
        self.assertEqual(next_operations[0][0], 'arm_stop')
        self.assertEqual(next_operations[1][0], 'robot_read')
        self.assertEqual(next_operations[0][1], 9)
        self.assertTrue(trial.robot.closed and trial.source.closed)

    def test_pending_blocks_reengagement_until_stable_then_captures_fresh_reference(self):
        trial = self.exercise(release_at=(9,20,21,22,23))
        self.assertIsNone(trial.error)
        request = next(e for e in trial.events if e['event'] == 'stop_requested')
        confirmed = next(e for e in trial.events if e['event'] == 'stop_confirmed')
        self.assertGreaterEqual(confirmed['elapsed_ms'], 120)
        self.assertGreaterEqual(confirmed['window_duration_ms'], 120)
        self.assertFalse([call for call in trial.trace if call[0] == 'arm_target'
                          and request['pc_monotonic_ns'] <= call[2] <= confirmed['pc_monotonic_ns']])
        pending = [r for r in trial.rows if r['status'] == 'awaiting_stop_confirmation']
        self.assertGreaterEqual(len(pending), 4)
        self.assertTrue(any(r['xr']['grip'] == 1 for r in pending))
        self.assertTrue(all(r['command_joint_deg'] is None for r in pending))
        starts = [e for e in trial.events if e['event'] == 'segment_start']
        self.assertGreaterEqual(len(starts), 2)
        self.assertGreaterEqual(starts[1]['pc_monotonic_ns'], confirmed['pc_monotonic_ns'])
        ref = next(r for r in trial.rows if r['status'] == 'clutch_reference' and r['segment_id'] == 2)
        np.testing.assert_allclose(ref['requested_pose']['position_m'],
                                   ref['control_feedback_pose']['position_m'], atol=1e-12)
        self.assertTrue(any(call[0] == 'arm_target' and call[2] > confirmed['pc_monotonic_ns']
                            for call in trial.trace))

    def test_quick_repress_cannot_resume_without_new_release_after_stability(self):
        trial = self.exercise(release_at=9, duration=.8)
        self.assertIsNone(trial.error)
        self.assertTrue(any(e['event']=='stop_confirmed' for e in trial.events))
        self.assertFalse(any(e['event']=='arm_rearm_authorized' for e in trial.events))
        self.assertEqual(len([e for e in trial.events if e['event']=='segment_start']), 1)
        self.assertEqual(trial.robot.stop_count, 1)
        self.assertTrue(any(e['event']=='cleanup_stop_not_repeated' for e in trial.events))

    def test_ending_while_stop_pending_completes_original_request_without_retry(self):
        trial = self.exercise(release_at=9, duration=.2)
        self.assertIsNone(trial.error)
        requests = [e for e in trial.events if e['event']=='stop_requested']
        self.assertEqual(len(requests), 1)
        confirmed = next(e for e in trial.events if e['event']=='stop_confirmed')
        self.assertEqual(confirmed['requested_monotonic_ns'], requests[0]['requested_monotonic_ns'])
        self.assertEqual(confirmed['stop_phase'], 'original_stop_completion')
        self.assertEqual(trial.robot.stop_count, 1)

    def test_new_motion_after_rearm_requires_a_final_stop(self):
        trial = self.exercise(release_at=(9,20,21,22,23), duration=.8)
        self.assertIsNone(trial.error)
        self.assertTrue(any(e['event']=='arm_rearm_authorized' for e in trial.events))
        self.assertEqual(trial.robot.stop_count, 2)
        self.assertTrue(any(e.get('stop_phase')=='final_stop' for e in trial.events))

    def test_motion_persisting_for_one_second_faults_and_retries_stop(self):
        trial = self.exercise(drift=True, duration=2)
        self.assertIn('Arm stop not confirmed', trial.error)
        failure = next(e for e in trial.events if e['event'] == 'stop_unconfirmed')
        self.assertEqual(failure['reason'], 'timeout')
        self.assertGreaterEqual(failure['elapsed_ms'], 1000)
        self.assertGreaterEqual(trial.robot.stop_count, 2)
        request = next(e for e in trial.events if e['event'] == 'stop_requested')
        self.assertFalse([call for call in trial.trace if call[0] == 'arm_target'
                          and call[2] >= request['pc_monotonic_ns']])
        self.assertIn('fault', trial.metadata['result'])
        self.assertTrue(trial.robot.closed and trial.source.closed)

    def test_synthetic_release_during_stop_does_not_clear_existing_hold_latch(self):
        # An IK hold is followed by actual Grip held until sample20. A synthetic
        # release for stop monitoring must not secretly permit a new segment.
        trial = self.exercise(release_at=(20,21,22,23,24), ik_failure_at=7, duration=.8)
        self.assertIsNone(trial.error)
        self.assertTrue(any(e['event'] == 'hold' and e['reason'] == 'ik_no_solution'
                            for e in trial.events))
        held_rows = [r for r in trial.rows if 7 * 20_000_000 <= r['xr']['timestamp_ns'] < 20 * 20_000_000]
        self.assertTrue(all(r['state'] == 'HOLD' for r in held_rows))
        self.assertTrue(all(r['command_joint_deg'] is None for r in held_rows))
        starts = [e for e in trial.events if e['event'] == 'segment_start']
        self.assertGreaterEqual(len(starts), 2)
        self.assertTrue(any(r['status'] == 'release_grip_to_retry' for r in held_rows))

    def test_dry_run_never_constructs_stop_monitor_or_executes_stop(self):
        with patch('teleop_toolkit.runtime.StopMonitor',
                   side_effect=AssertionError('Dry-run must not construct a stop monitor')):
            trial = self.exercise(motion=False)
        self.assertIsNone(trial.error)
        self.assertEqual(trial.metadata['arm_tx'], 0)
        self.assertEqual(trial.metadata['stop_tx'], 0)
        self.assertEqual(trial.robot.stop_count, 0)
        self.assertFalse([e for e in trial.events if e['event'].startswith('stop_')])

    def test_one_shot_unbounded_live_loop_consumes_authority_and_keeps_normal_bytes(self):
        trial = self.exercise(one_shot=True)
        self.assertIsNone(trial.error)
        self.assertEqual(trial.result['result'], 'duration_limit')
        self.assertGreater(trial.metadata['arm_tx'], 0)
        self.assertTrue(all(bounds == {'min': None, 'max': None}
                            for bounds in trial.metadata['config']['safety']['workspace'].values()))
        self.assertTrue(trial.normal_unchanged)
        self.assertEqual(trial.marker['phase'], 'finished')
        self.assertTrue(trial.marker['temporary_mode_authority_expired'])
        self.assertTrue(trial.marker['normal_config_unchanged'])
        self.assertTrue(trial.metadata['one_shot']['normal_config_unchanged'])
        self.assertTrue(any(e['event'] == 'one_shot_normal_configuration_restored'
                            for e in trial.events))

    def test_speedup_requires_first_grip_stop_and_new_released_grip(self):
        trial = self.exercise(one_shot=True, speedup=True, release_at=(9,20,21,22,23), duration=1.)
        self.assertIsNone(trial.error)
        checked = next(e for e in trial.events if e['event'] == 'speedup_stop_check_passed')
        enabled = next(e for e in trial.events if e['event'] == 'speedup_rates_enabled')
        confirmed = next(e for e in trial.events if e['event'] == 'stop_confirmed')
        self.assertGreaterEqual(checked['pc_monotonic_ns'], confirmed['pc_monotonic_ns'])
        self.assertGreater(enabled['pc_monotonic_ns'], checked['pc_monotonic_ns'])
        self.assertGreaterEqual(enabled['pc_monotonic_ns'], 100_000_000_000 + 19 * 20_000_000)
        self.assertEqual(enabled['rates']['max_angular_speed_deg_s'], 12)
        self.assertEqual(enabled['rates']['max_linear_speed_m_s'], .04)
        refs = [r for r in trial.rows if r['status'] == 'clutch_reference']
        self.assertEqual(len(refs), 2)
        self.assertGreater(refs[1]['pc_monotonic_ns'], enabled['pc_monotonic_ns'])
        np.testing.assert_allclose(refs[1]['requested_pose']['position_m'],
            refs[1]['control_feedback_pose']['position_m'], atol=1e-12)
        self.assertTrue(any(r['arm_tx'] > refs[1]['arm_tx'] for r in trial.rows))
        self.assertTrue(trial.marker['temporary_mode_authority_expired'])

    def test_stop_failure_never_enables_speedup(self):
        trial = self.exercise(one_shot=True, speedup=True, drift=True, duration=2.)
        self.assertIn('Arm stop not confirmed', trial.error)
        self.assertFalse(any(e['event'].startswith('speedup_') for e in trial.events))
        self.assertTrue(trial.marker['temporary_mode_authority_expired'])

    def test_quick_repress_keeps_low_stage_until_a_new_grip_release(self):
        trial = self.exercise(one_shot=True, speedup=True, release_at=9, duration=.8)
        self.assertIsNone(trial.error)
        self.assertTrue(any(e['event'] == 'speedup_stop_check_passed' for e in trial.events))
        self.assertFalse(any(e['event'] == 'speedup_rates_enabled' for e in trial.events))
        self.assertEqual(len([e for e in trial.events if e['event'] == 'segment_start']), 1)


if __name__ == '__main__':
    unittest.main()
