"""Wrist button workflow through the real runtime, with no physical devices."""
import unittest

import numpy as np

from test_operator_stop import sample
import test_operator_stop_runtime as stop_runtime


class RecoverySource(stop_runtime.StopSource):
    def __init__(self,clock,*,interrupt=None,verified=True):
        super().__init__(clock);self.interrupt=interrupt;self.verified=verified

    def controls(self):
        t=round(self.clock.now-self.base,5)
        grip=float(.14<=t<.52 or t>=.90)
        trigger=float(.06<=t<.08 or self.verified and .30<=t<.32
            or self.verified and .60<=t<.62 or not self.verified and .72<=t<.74)
        left=False
        if t>=1.10:
            if self.interrupt=='trigger':trigger=1.
            if self.interrupt=='exit':left=True
            if self.interrupt=='grip':grip=0.
        return t,grip,trigger,left

    def read_operator_controls(self):
        t,grip,trigger,left=self.controls()
        return sample(self.clock.monotonic_ns(),grip=grip,trigger=trigger,left_click=left,
            right_click=.80<=t<.82,left_axis=[.5 if self.interrupt=='stick' and t>=1.10 else 0.,0.])


class WristRuntimeTests(unittest.TestCase):
    def exercise(self,**options):
        def setup(c,robot):
            c['control']['wrist_recovery']=dict(enabled=True)
            c['safety']['joint_limit_margin_deg']=10.
            robot.joint_deg[3]=159.
        return stop_runtime.OperatorStopRuntimeTests().exercise(seconds=3.,setup=setup,
            source_class=RecoverySource,**options)

    def test_recovery_uses_only_wrist_and_finishes_in_stop_lock(self):
        r=self.exercise();self.assertIsNone(r.error,r.console)
        armed=next(e for e in r.events if e['event']=='wrist_recovery_armed')
        start=next(e for e in r.events if e['event']=='segment_start' and e.get('control_mode')=='wrist_recovery')
        cmds=[e for e in r.events if e['event']=='arm_command' and e['started_ns']>=start['pc_monotonic_ns']]
        self.assertTrue(cmds,r.console)
        for e in cmds:np.testing.assert_array_equal(e['joint_deg'][:3],armed['start_joint_deg'][:3])
        self.assertLess(cmds[-1]['joint_deg'][3],armed['start_joint_deg'][3])
        self.assertLessEqual(armed['start_joint_deg'][3]-cmds[-1]['joint_deg'][3],3.)
        complete=next(e for e in r.events if e.get('reason')=='operator_wrist_recovery_completed')
        self.assertFalse(any(t>complete['pc_monotonic_ns'] for t in r.robot.sent_times))
        self.assertTrue(any(row['control_mode']=='wrist_recovery' for row in r.rows))
        self.assertFalse(any(row['demonstration_valid'] for row in r.rows if row['control_mode']=='wrist_recovery'))

    def test_trigger_left_click_grip_release_and_stick_all_interrupt_recovery(self):
        for interrupt in ('trigger','exit','grip','stick'):
            with self.subTest(interrupt=interrupt):
                r=self.exercise(interrupt=interrupt)
                self.assertIsNone(r.error,r.console)
                self.assertTrue(any(e['event']=='wrist_recovery_armed' for e in r.events),r.console)
                self.assertTrue(any(r.base+900000000<=t<r.base+1100000000 for t in r.robot.sent_times),r.console)
                self.assertFalse(any(t>=r.base+1100000000 for t in r.robot.sent_times),r.console)
                if interrupt=='exit':self.assertEqual(r.metadata['result'],'operator_stop_exit')

    def test_a_confirmed_intentional_trigger_stop_is_required_first(self):
        r=self.exercise(verified=False)
        self.assertIsNone(r.error,r.console)
        self.assertFalse(any(e['event']=='wrist_recovery_armed' for e in r.events))
        self.assertTrue(any(e['event']=='wrist_recovery_request_rejected' for e in r.events))


if __name__=='__main__':unittest.main()
