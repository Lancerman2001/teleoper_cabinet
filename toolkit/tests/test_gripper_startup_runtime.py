"""Virtual-clock A/B cold-start tests, without any arm SDK capability."""
from copy import deepcopy
import io
import json
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch

from teleop_toolkit.config import load_config
from teleop_toolkit.gripper_startup import ABInputGate, run_gripper_startup


UNKNOWN = dict(enable_state=0, status=0, error=0, mode=0, current_force=0, temperature=0, actpos=0)
READY = dict(enable_state=1, status=1, error=0, mode=1, current_force=24, temperature=30, actpos=1001)


def profile():
    c = load_config()
    c['robot'].update(gripper_cold_start=True, stop_mode='slow', stop_hold_current_joint=False)
    c['control'].update(gripper_cold_start_test=True, arm_enabled=False,
        gripper_enabled=True, trial_mode=False, one_shot_free_workspace=False,
        one_shot_speedup_trial=False, verify_grip_stop=False, verify_stop_before_speedup=False)
    c['safety'].update(axes_confirmed=False, emergency_stop_confirmed=True,
        workspace={axis: dict(min=None, max=None) for axis in 'xyz'})
    c['recording']['camera']['enabled'] = False
    return c


class Clock:
    now = 100.

    def monotonic(self): return self.now
    def monotonic_ns(self): return round(self.now*1e9)
    def sleep(self, seconds): self.now += max(0, seconds)


class Source:
    def __init__(self, a=(), b=(), restart_at=None):
        self.a, self.b, self.restart_at = set(a), set(b), restart_at
        self.i = 0
        self.closed = False

    def connect(self): pass

    def read(self):
        self.i += 1
        stamp = self.i if self.restart_at is None or self.i < self.restart_at else self.i-self.restart_at+1
        return SimpleNamespace(timestamp_ns=stamp*20_000_000,
            right_a=self.i in self.a, right_b=self.i in self.b,
            right_trigger=1., right_grip=1.)

    def close(self): self.closed = True


class Worker:
    def __init__(self, clock, phase='WAIT_INIT_A', fail=False):
        self.clock, self.phase, self.fail = clock, phase, fail
        self.calls, self.events = [], []
        self.next_id = 0
        self.pending = None
        self.closed = False
        self.cancel_count = 0

    def metadata(self):
        return dict(bootstrap_phase=self.phase, tool_voltage_type=0 if self.phase=='POWER_OFF' else 2,
                    state=READY.copy() if self.phase=='READY' else UNKNOWN.copy())

    def start(self): return self.metadata()

    def event(self, name, request, **kw):
        return dict(event=name, request_id=request['id'], kind=request['kind'],
                    pc_monotonic_ns=self.clock.monotonic_ns(), **kw)

    def submit_bootstrap(self, position, *, deadline_ns):
        return self.submit_request('bootstrap', position, deadline_ns)

    def submit(self, position, *, deadline_ns):
        return self.submit_request('move', position, deadline_ns)

    def submit_request(self, kind, position, deadline):
        assert deadline > self.clock.monotonic_ns()
        self.next_id += 1
        request = dict(id=self.next_id, kind=kind, position=position,
            done=self.clock.monotonic()+.08)
        self.calls.append((kind, position))
        self.pending = request
        self.events.append(self.event('gripper_started', request))
        return request['id']

    def poll(self):
        if self.pending and self.clock.monotonic() >= self.pending['done']:
            req, self.pending = self.pending, None
            if self.fail:
                self.events.append(self.event('gripper_fault', req, error='synthetic SDK failure'))
            else:
                if req['kind']=='bootstrap':
                    power_only = self.phase=='POWER_OFF'
                    self.phase = 'WAIT_INIT_A' if power_only else 'READY'
                    self.events.append(self.event('gripper_bootstrap_result', req,
                        phase=self.phase, tool_voltage_type=2,
                        state=UNKNOWN.copy() if power_only else READY.copy(),
                        supply_write_attempted=power_only, supply_write_succeeded=power_only,
                        jaw_write_attempted=not power_only, jaw_write_succeeded=not power_only))
                self.events.append(self.event('gripper_completed', req))
        out, self.events = self.events, []
        return out

    def cancel_pending(self, *, hold):
        self.cancel_count += 1
        if self.pending:
            self.events.append(self.event('gripper_cancelled', self.pending))
            self.pending = None

    def close(self, *, hold):
        self.closed = True
        self.cancel_pending(hold=hold)
        return self.poll()


class Reader:
    def __init__(self): self.closed = False
    def connect(self): return self.read_bootstrap_status()
    def read_bootstrap_status(self):
        return dict(bootstrap_phase='WAIT_INIT_A', tool_voltage_type=2, state=UNKNOWN.copy())
    def close(self): self.closed = True


class StartupRuntimeTests(unittest.TestCase):
    def run_test(self, *, phase='WAIT_INIT_A', a=(), b=(), motion=True, fail=False, restart_at=None):
        c, clock = profile(), Clock()
        source, reader = Source(a,b,restart_at), Reader()
        worker = Worker(clock,phase,fail)
        # This module intentionally has no RealManBackend or other arm adapter.
        hardware = SimpleNamespace(XrSource=lambda: source, InputUnavailable=ValueError)
        error = None
        with tempfile.TemporaryDirectory() as tmp:
            c['recording']['root'] = tmp
            with patch.dict('sys.modules', {'teleop_toolkit.hardware': hardware}), \
                 patch('teleop_toolkit.gripper_startup.GripperWorker', return_value=worker) as worker_type, \
                 patch('teleop_toolkit.gripper_startup._SDKDriver', return_value=reader), \
                 patch('teleop_toolkit.gripper_startup.time.monotonic', side_effect=clock.monotonic), \
                 patch('teleop_toolkit.gripper_startup.time.monotonic_ns', side_effect=clock.monotonic_ns), \
                 patch('teleop_toolkit.gripper_startup.time.sleep', side_effect=clock.sleep), \
                 patch('builtins.input', return_value='OK'), \
                 patch('sys.stdout', new_callable=io.StringIO):
                try: run_gripper_startup(c,enable_motion=motion,seconds=.8)
                except RuntimeError as e:error=str(e)
                if not motion:worker_type.assert_not_called()
            d=next(Path(tmp).glob('session-*'))
            meta=json.loads((d/'session.json').read_text())
            rows=[json.loads(x) for x in (d/'states.jsonl').read_text().splitlines()]
            events=[json.loads(x) for x in (d/'events.jsonl').read_text().splitlines()]
        for name in ['arm_tx','arm_attempts','stop_tx','stop_attempts','stop_hold_tx']:
            self.assertEqual(meta[name],0)
            self.assertTrue(all(r[name]==0 for r in rows))
        self.assertFalse(meta['arm_capability_enabled'])
        self.assertFalse(meta['arm_backend_constructed'])
        self.assertTrue(source.closed)
        return SimpleNamespace(worker=worker,reader=reader,meta=meta,rows=rows,events=events,error=error)

    def test_unknown_first_b_is_ignored_then_a_initializes_then_b_can_close(self):
        t=self.run_test(a=(5,),b=(3,7,12))
        self.assertIsNone(t.error)
        self.assertEqual(t.worker.calls,[('bootstrap',400),('move',1)])
        self.assertEqual(t.meta['gripper_init_open_tx'],1)
        self.assertEqual(t.meta['gripper_tx'],2)
        self.assertTrue(any(e.get('reason')=='b_ignored_until_initialized' for e in t.events))
        self.assertTrue(any(e.get('reason')=='busy_button_ignored' for e in t.events))

    def test_power_off_requires_two_distinct_a_actions_before_b(self):
        t=self.run_test(phase='POWER_OFF',a=(5,14),b=(3,11,24))
        self.assertIsNone(t.error)
        self.assertEqual(t.worker.calls,[('bootstrap',400),('bootstrap',400),('move',1)])
        self.assertEqual(t.meta['tool_power_tx'],1)
        self.assertEqual(t.meta['gripper_init_open_tx'],1)
        self.assertEqual(t.meta['gripper_tx'],2)

    def test_ready_start_is_idle_and_first_a_and_b_are_regular_moves(self):
        idle=self.run_test(phase='READY')
        self.assertEqual(idle.worker.calls,[])
        active=self.run_test(phase='READY',a=(5,),b=(12,))
        self.assertEqual(active.worker.calls,[('move',400),('move',1)])
        self.assertNotIn('tool_power_tx',active.meta)
        self.assertNotIn('gripper_init_open_tx',active.meta)

    def test_initially_held_ab_never_moves_and_trigger_grip_do_not_arm_anything(self):
        t=self.run_test(a=range(1,50),b=range(1,50))
        self.assertEqual(t.worker.calls,[])
        self.assertTrue(all(not r['input_ready'] for r in t.rows))

    def test_dry_run_reads_unknown_state_but_ab_never_writes(self):
        t=self.run_test(motion=False,a=(5,14),b=(3,7,24))
        self.assertEqual(t.worker.calls,[])
        self.assertEqual(t.meta['gripper_tx'],0)
        self.assertTrue(t.reader.closed)

    def test_sdk_failure_faults_and_closes_without_arm_fallback(self):
        t=self.run_test(a=(5,),b=(12,),fail=True)
        self.assertIn('synthetic SDK failure',t.error)
        self.assertEqual(t.meta['result'],'fault')
        self.assertTrue(t.worker.closed)

    def test_restart_requires_release_and_no_held_button_is_replayed(self):
        t=self.run_test(restart_at=5,a=(5,6,7,14))
        self.assertEqual(t.worker.calls,[('bootstrap',400)])
        self.assertGreaterEqual(t.worker.cancel_count,1)

    def test_normal_arm_runtime_rejects_cold_mode_before_constructing_hardware(self):
        from teleop_toolkit.runtime import run_live
        with self.assertRaisesRegex(ValueError,'gripper-startup-test'):
            run_live(profile(),enable_motion=True)

    def test_connection_failure_is_recorded_with_zero_actuator_calls(self):
        c, reader, source = profile(), Reader(), Source()
        hardware = SimpleNamespace(XrSource=lambda: source, InputUnavailable=ValueError)
        with tempfile.TemporaryDirectory() as tmp:
            c['recording']['root'] = tmp
            with patch.dict('sys.modules', {'teleop_toolkit.hardware': hardware}), \
                 patch('teleop_toolkit.gripper_startup._SDKDriver', return_value=reader), \
                 patch.object(reader, 'connect', side_effect=RuntimeError('connection denied')), \
                 patch('sys.stdout', new_callable=io.StringIO):
                with self.assertRaisesRegex(RuntimeError, 'connection denied'):
                    run_gripper_startup(c, seconds=1)
            session = next(Path(tmp).glob('session-*'))
            meta = json.loads((session / 'session.json').read_text())
            self.assertEqual(meta['result'], 'fault')
            self.assertIsNone(meta['device_info'])
            for counter in ('arm_tx', 'arm_attempts', 'stop_tx', 'gripper_tx'):
                self.assertEqual(meta[counter], 0)
            self.assertIn('connection denied', (session / 'events.jsonl').read_text())
            self.assertTrue(reader.closed)
            self.assertTrue(source.closed)


class InputGateTests(unittest.TestCase):
    def frame(self,t,a=False,b=False):
        return SimpleNamespace(timestamp_ns=t,right_a=a,right_b=b,right_trigger=1,right_grip=1)

    def test_stale_input_invalidates_once_and_requires_release(self):
        gate=ABInputGate(200)
        gate.tick(self.frame(1),0)
        gate.tick(self.frame(2),20_000_000)
        self.assertTrue(gate.armed)
        self.assertTrue(gate.tick(self.frame(2),221_000_000)[2])
        self.assertFalse(gate.tick(self.frame(2),240_000_000)[2])
        self.assertEqual(gate.tick(self.frame(3,True),260_000_000)[0],[])
        gate.tick(self.frame(4),280_000_000)
        self.assertEqual(gate.tick(self.frame(5,True),300_000_000)[0],['A'])


if __name__=='__main__': unittest.main()
