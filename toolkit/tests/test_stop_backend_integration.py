"""Real runtime + guarded backend against fake SDK endpoints only."""
from copy import deepcopy
import io
import json
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import test_hardware as hardware_fixtures
import test_grip_stop_runtime as runtime_fixtures
from teleop_toolkit.config import load_config
from teleop_toolkit.runtime import run_live


class StopBackendIntegrationTests(unittest.TestCase):
    def test_actual_backend_latch_accepts_only_fresh_runtime_rearm_proof(self):
        helper = hardware_fixtures.BackendTests()
        self.addCleanup(helper.doCleanups)
        backend, sdk_arm = helper.backend(motion=True)
        backend.config.update(stop_mode='quick', stop_hold_current_joint=False)
        config = deepcopy(load_config())
        config['robot'].update(stop_mode='quick', stop_hold_current_joint=False)
        config['control'].update(trial_mode=True, arm_enabled=True, gripper_enabled=False,
            scale_factor=.8, motion_budget_s=60, verify_grip_stop=False)
        xyz = sdk_arm.state['pose'][:3]
        config['safety'].update(axes_confirmed=False, emergency_stop_confirmed=True,
            intent_policy='bounded', max_linear_speed_m_s=.02,
            max_angular_speed_deg_s=6, max_joint_velocity_deg_s=8, max_joint_step_deg=.16,
            stop_confirmation_timeout_s=2.0,
            workspace={axis: dict(min=x-.05,max=x+.05) for axis,x in zip('xyz',xyz)})
        clock, trace = runtime_fixtures.Clock(), []
        source = runtime_fixtures.Source(config,clock,trace,release_at=(9,20,21,22,23))
        sdk_trace = []
        send, stop = sdk_arm.rm_movej_canfd, sdk_arm.rm_set_arm_stop

        def send_joint(*args, **kwargs):
            sdk_trace.append(('joint',clock.monotonic_ns()))
            return send(*args, **kwargs)

        def quick_stop():
            sdk_trace.append(('stop',clock.monotonic_ns()))
            return stop()

        sdk_arm.rm_movej_canfd, sdk_arm.rm_set_arm_stop = send_joint, quick_stop
        def construct_backend(*args, **kwargs):
            backend.stop_confirmation_timeout_s = kwargs['stop_confirmation_timeout_s']
            return backend

        hardware = SimpleNamespace(InputUnavailable=ValueError,
            RealManBackend=construct_backend,XrSource=lambda:source)
        with tempfile.TemporaryDirectory() as tmp:
            config['recording']['root'] = tmp
            with patch.dict('sys.modules',{'teleop_toolkit.hardware':hardware}), \
                 patch('builtins.input',return_value='OK'), patch('sys.stdout',new_callable=io.StringIO), \
                 patch('teleop_toolkit.runtime.time.monotonic',side_effect=clock.monotonic), \
                 patch('teleop_toolkit.runtime.time.monotonic_ns',side_effect=clock.monotonic_ns), \
                 patch('teleop_toolkit.runtime.time.sleep',side_effect=clock.sleep):
                result = run_live(config,enable_motion=True,seconds=.8)
            directory = next(Path(tmp).glob('session-*'))
            metadata = json.loads((directory/'session.json').read_text())
            events = [json.loads(line) for line in (directory/'events.jsonl').read_text().splitlines()]
        self.assertEqual(result['result'],'duration_limit')
        self.assertTrue(metadata['verify_grip_stop'])  # Cannot opt out with old flag.
        requested = [e for e in events if e['event']=='stop_requested']
        self.assertEqual(requested[0]['confirmation_timeout_ms'], 2000)
        authorized = [e for e in events if e['event']=='arm_rearm_authorized']
        self.assertEqual(len(authorized),1)
        first_stop = next(stamp for kind,stamp in sdk_trace if kind=='stop')
        self.assertFalse([stamp for kind,stamp in sdk_trace if kind=='joint'
                         and first_stop <= stamp <= authorized[0]['pc_monotonic_ns']])
        self.assertEqual(sum(kind=='stop' for kind,stamp in sdk_trace),2)
        self.assertFalse(any(e.get('hold_attempted') for e in events if e['event']=='stop_report'))
        self.assertTrue(backend._arm_stop_latched)


if __name__ == '__main__':
    unittest.main()
