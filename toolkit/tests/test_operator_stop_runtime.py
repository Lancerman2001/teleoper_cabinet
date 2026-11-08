"""Exercise the actual runtime with an in-memory robot and deterministic XR.

Physical controller connection and XR initialization are explicitly forbidden.
"""
from copy import deepcopy
import io
import json
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import numpy as np

from teleop_toolkit import hardware
from teleop_toolkit.config import load_config
from teleop_toolkit.runtime import run_live
from teleop_toolkit.recording import SessionRecorder
from test_fine_runtime import FineLoopRobot, VirtualClock
from test_operator_stop import sample


class StopSource:
    def __init__(self, clock, *, kind='trigger', fine=False, reset=False, invalid_pose=False,
                 late=False, unavailable=False, initial_exit=False):
        self.clock=clock;self.base=clock.now;self.kind=kind;self.fine=fine;self.reset=reset
        self.invalid_pose=invalid_pose;self.late=late;self.unavailable=unavailable;self.initial_exit=initial_exit
        self.closed=False;self.calls_at=None;self.calls=0

    def connect(self):pass

    def controls(self):
        t=round(self.clock.now-self.base,5)
        grip=float(.14<=t<(.52 if self.reset else 2.))
        trigger=float(.06<=t<.08 or self.reset and .60<=t<.62)
        if self.reset and t>=.66:grip=1.
        stop=.30<=t<.32
        if self.kind=='trigger' and stop:trigger=1.
        left=self.initial_exit or self.kind=='exit' and t>=.30
        if self.kind=='escalate':
            if stop:trigger=1.
            left=t>=.34
        return t,grip,trigger,left

    def read_operator_controls(self):
        t,grip,trigger,left=self.controls();now=self.clock.monotonic_ns()
        if self.calls_at!=now:self.calls_at=now;self.calls=0
        self.calls+=1
        if self.late and .30<=t<.32 and self.calls<3:trigger=0.
        if self.unavailable and t>=.30:return dict(valid=False,pc_read_ns=now,error='synthetic loss')
        return sample(now,grip=grip,trigger=trigger,left_click=left,
            y=self.fine and .10<=t<.12,right_axis=[0.,.4 if self.fine and grip else 0.])

    def read(self):
        t,grip,trigger,left=self.controls()
        if self.invalid_pose and t>=.30:raise hardware.InputUnavailable('synthetic pose loss')
        # Small bounded hand movement. A separate post-reset reference is needed.
        return SimpleNamespace(timestamp_ns=self.clock.monotonic_ns(),
            right_pose=np.array([.2+.005*t,.4,-.3,0.,0.,0.,1.]),right_grip=grip,
            right_trigger=trigger,right_a=False,right_b=False)

    def read_motion_controls(self):
        t,grip,_,_=self.controls();now=self.clock.monotonic_ns()
        return dict(valid=True,timestamp_ns=now,pc_read_ns=now,left_y=self.fine and .10<=t<.12,
            right_axis=[0.,.4 if self.fine and grip else 0.],left_axis=[0.,0.])

    def close(self):self.closed=True


class OperatorStopRuntimeTests(unittest.TestCase):
    def exercise(self, *, dry=False, seconds=.9, setup=None, source_class=StopSource, **options):
        clock=VirtualClock();c=deepcopy(load_config())
        c['robot'].update(stop_mode='quick',stop_hold_current_joint=False)
        c['control'].update(operator_stop_buttons=True,gripper_enabled=False,motion_budget_s=10,
            fine=dict(enabled=True,axes_confirmed=True))
        c['safety'].update(axes_confirmed=True,emergency_stop_confirmed=True,
            stop_confirmation_timeout_s=2.,workspace={k:dict(min=-1.,max=1.) for k in 'xyz'})
        c['recording']['camera']['enabled']=False;c['recording'].pop('episodes',None)
        robot=FineLoopRobot(clock,c['robot'],motion=not dry);source=source_class(clock,**options)
        robot.stop_confirmation_timeout_s=c['safety']['stop_confirmation_timeout_s']
        if setup is not None:setup(c,robot)
        with tempfile.TemporaryDirectory() as temp:
            c['recording']['root']=temp
            with patch('Robotic_Arm.rm_robot_interface.RoboticArm.rm_create_robot_arm',
                       side_effect=AssertionError('REAL ROBOT CONNECTION FORBIDDEN')) as physical, \
                 patch('xrobotoolkit_sdk.init',side_effect=AssertionError('REAL XR INITIALIZATION FORBIDDEN')) as xr, \
                 patch.object(hardware,'RealManBackend',return_value=robot), \
                 patch.object(hardware,'XrSource',return_value=source), \
                 patch('builtins.input',return_value='OK'), \
                 patch('sys.stdout',new_callable=io.StringIO) as console, \
                 patch('teleop_toolkit.runtime.time.monotonic',side_effect=clock.monotonic), \
                 patch('teleop_toolkit.runtime.time.monotonic_ns',side_effect=clock.monotonic_ns), \
                 patch('teleop_toolkit.runtime.time.sleep',side_effect=clock.sleep):
                error=None
                try:run_live(c,enable_motion=not dry,seconds=seconds)
                except RuntimeError as exc:error=str(exc)
                physical.assert_not_called();xr.assert_not_called()
            path=next(Path(temp).glob('session-*'))
            metadata=json.loads((path/'session.json').read_text())
            events=[json.loads(v) for v in (path/'events.jsonl').read_text().splitlines()]
            rows=[json.loads(v) for v in (path/'states.jsonl').read_text().splitlines()]
        return SimpleNamespace(error=error,metadata=metadata,events=events,rows=rows,robot=robot,
            source=source,console=console.getvalue(),base=round(source.base*1e9))

    def test_trigger_latches_in_coarse_and_fine_even_with_grip_held(self):
        for fine in (False,True):
            r=self.exercise(fine=fine)
            self.assertIsNone(r.error,r.console)
            self.assertTrue(r.robot.sent_times,r.console)
            self.assertTrue(all(t<r.base+300000000 for t in r.robot.sent_times))
            self.assertTrue(any(e['event']=='operator_stop_requested' for e in r.events))
            if fine:self.assertTrue(any(row.get('control_mode')=='fine' for row in r.rows),r.console)
            self.assertFalse(any(e['event']=='operator_stop_reset' for e in r.events))
            self.assertEqual(r.metadata['result'],'duration_limit')

    def test_explicit_reset_creates_new_alignment_and_requires_new_grip(self):
        r=self.exercise(reset=True)
        self.assertIsNone(r.error,r.console)
        reset=next(e for e in r.events if e['event']=='operator_stop_reset')
        self.assertGreaterEqual(reset['pc_monotonic_ns'],r.base+600000000)
        self.assertTrue(any(t>=r.base+660000000 for t in r.robot.sent_times),r.console)
        self.assertFalse(any(r.base+300000000<=t<r.base+660000000 for t in r.robot.sent_times))

    def test_left_click_stops_and_exits_without_pose_tracking(self):
        r=self.exercise(kind='exit',invalid_pose=True)
        self.assertIsNone(r.error,r.console)
        self.assertEqual(r.metadata['result'],'operator_stop_exit')
        self.assertTrue(r.source.closed and r.robot.closed)
        self.assertTrue(all(t<r.base+300000000 for t in r.robot.sent_times))
        self.assertGreaterEqual(r.metadata['stop_confirmed'],1)

    def test_exit_button_held_at_startup_never_moves_arm(self):
        r=self.exercise(initial_exit=True)
        self.assertIsNone(r.error,r.console)
        self.assertEqual(r.metadata['result'],'operator_stop_exit')
        self.assertEqual(r.robot.sent_times,[])

    def test_left_click_can_exit_while_trigger_stop_is_pending(self):
        r=self.exercise(kind='escalate')
        self.assertIsNone(r.error,r.console)
        self.assertEqual(r.metadata['result'],'operator_stop_exit')
        self.assertEqual(sum(e['event']=='stop_requested' for e in r.events),1)

    def test_late_press_cannot_send_the_already_planned_target(self):
        r=self.exercise(late=True)
        self.assertIsNone(r.error,r.console)
        self.assertFalse(any(t>=r.base+300000000 for t in r.robot.sent_times))

    def test_missing_operator_input_latches_instead_of_ignoring_stop_buttons(self):
        r=self.exercise(unavailable=True)
        self.assertIsNone(r.error,r.console)
        self.assertFalse(any(t>=r.base+300000000 for t in r.robot.sent_times))
        self.assertTrue(any(e.get('reason')=='operator_stop_input_unavailable' for e in r.events))

    def test_dry_run_exit_sends_no_actuator_calls(self):
        r=self.exercise(kind='exit',dry=True)
        self.assertIsNone(r.error,r.console)
        self.assertEqual(r.metadata['result'],'operator_stop_exit')
        for key in ('arm_tx','gripper_tx','stop_tx'):self.assertEqual(r.metadata[key],0)

    def test_stop_sdk_failure_is_reported_as_fault_and_never_resume(self):
        def setup(c,robot):
            def fail():raise RuntimeError('synthetic controller stop failure')
            robot.stop=fail
        r=self.exercise(kind='exit',setup=setup)
        self.assertIn('synthetic controller stop failure',r.error or '')
        self.assertNotEqual(r.metadata['result'],'operator_stop_exit')
        self.assertFalse(any(t>=r.base+300000000 for t in r.robot.sent_times))

    def test_failed_stability_confirmation_cannot_be_reported_as_successful_exit(self):
        def setup(c,robot):
            read=robot.read
            def moving_feedback():
                if robot._arm_stop_latched:robot.joint_deg[4]+=.05
                return read()
            robot.read=moving_feedback
        r=self.exercise(kind='exit',setup=setup)
        self.assertIn('timeout',r.error or '')
        self.assertEqual(r.metadata['result'],'fault_stop_failed')
        self.assertFalse(any(t>=r.base+300000000 for t in r.robot.sent_times))

    def test_recording_failure_does_not_prevent_the_operator_stop(self):
        original=SessionRecorder.event;robots=[];observed=[]
        def setup(c,robot):robots.append(robot)
        def failing_log(recorder,event,*args,**kwargs):
            if event.get('event')=='operator_stop_requested':
                observed.append(robots[0].stop_count)
                raise OSError('synthetic stop journal failure')
            return original(recorder,event,*args,**kwargs)
        with patch.object(SessionRecorder,'event',new=failing_log):
            r=self.exercise(kind='exit',setup=setup)
        self.assertEqual(observed,[1])
        self.assertIn('synthetic stop journal failure',r.error or '')
        self.assertFalse(any(t>=r.base+300000000 for t in r.robot.sent_times))


if __name__=='__main__':unittest.main()
