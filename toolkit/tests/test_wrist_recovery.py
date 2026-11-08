"""Independent matrix kinematics and virtual arm; no manufacturer device IO."""
from copy import deepcopy
from pathlib import Path
import unittest
import json

import numpy as np

from teleop_toolkit.config import load_config,validate_config
from teleop_toolkit.math3d import Pose,matrix_to_quat
from teleop_toolkit.planner import ReachabilityPlanner
from teleop_toolkit.simulation import SimulatedRobot
from teleop_toolkit.wrist_recovery import WristRecovery,RecoveryButtons
from test_operator_stop import sample


def synthetic_mdh_fk(q):
    # Independent matrix product using the public synthetic fixture only.
    fixture=json.loads((Path(__file__).parent/'fixtures/controller_dh.json').read_text())
    a,d,alpha,offset=(fixture['dh'][k] for k in ('a','d','alpha','offset'))
    total=np.eye(4)
    for i in range(6):
        c,s=np.cos(np.deg2rad(alpha[i])),np.sin(np.deg2rad(alpha[i]))
        rx=np.array([[1.,0.,0.,a[i]],[0.,c,-s,0.],[0.,s,c,0.],[0.,0.,0.,1.]])
        c,s=np.cos(np.deg2rad(q[i]+offset[i])),np.sin(np.deg2rad(q[i]+offset[i]))
        rz=np.array([[c,-s,0.,0.],[s,c,0.,0.],[0.,0.,1.,d[i]],[0.,0.,0.,1.]])
        total=total@rx@rz
    return Pose(total[:3,3],matrix_to_quat(total[:3,:3]))


class WristRecoveryTests(unittest.TestCase):
    def make(self,fk=synthetic_mdh_fk):
        c=deepcopy(load_config());c['safety'].update(joint_limit_margin_deg=10.,
            workspace={k:dict(min=-2.,max=2.) for k in 'xyz'})
        p=ReachabilityPlanner(lambda *_:None,[-178.]*5+[-360.],
            [178.,178.,145.,178.,178.,360.],dict(c['safety'],control_rate_hz=50))
        return WristRecovery(p,fk)

    def test_synthetic_geometry_matches_independent_reference_position(self):
        sample=json.loads((Path(__file__).parent/'fixtures/controller_dh.json').read_text())['samples'][0]
        np.testing.assert_allclose(synthetic_mdh_fk(sample['joint_deg']).position,
                                   sample['tcp_pose'][:3],atol=1e-9)

    def test_path_retreats_j4_and_never_moves_first_three_joints(self):
        for j5 in (-65.,-45.,-10.,6.,14.,17.):
            w=self.make();q=np.array([90.,25.,90.,167.9,j5,15.])
            path=w.prepare(q);self.assertIsNotNone(path,j5)
            self.assertLess(path.target[3],q[3]);self.assertLessEqual(q[3]-path.target[3],3.)
            self.assertGreater(path.target[5],q[5])
            np.testing.assert_array_equal(path.start[:3],path.target[:3])
            for f in np.linspace(0.,1.,101):
                pose=w.fk(path.start+f*(path.target-path.start))
                self.assertLessEqual(np.linalg.norm(pose.position-path.anchor.position),.0016001)

    def test_lower_j4_limit_uses_opposite_retreat(self):
        w=self.make();q=np.array([90.,25.,90.,-167.9,14.,15.]);p=w.prepare(q)
        self.assertIsNotNone(p);self.assertGreater(p.target[3],q[3]);self.assertLess(p.target[5],q[5])

    def test_not_near_limit_or_other_joint_outside_bounds_cannot_plan(self):
        for q in ([90.,25.,90.,0.,14.,15.],[169.,25.,90.,167.,14.,15.]):
            w=self.make();self.assertIsNone(w.prepare(q))

    def test_j6_limit_is_not_wrapped_or_ignored(self):
        w=self.make();self.assertIsNone(w.prepare([90.,25.,90.,167.9,14.,350.]))

    def test_each_live_step_rechecks_measured_drift_and_speed(self):
        w=self.make();q=np.array([90.,25.,90.,167.9,14.,15.]);self.assertIsNotNone(w.prepare(q))
        last=q.copy()
        for i in range(250):
            r=w.tick(q,1000000000+i*20000000,.02)
            self.assertTrue(r.accepted,r.status)
            self.assertLessEqual(np.max(np.abs(r.joint_deg-last)),.04000001)
            np.testing.assert_array_equal(r.joint_deg[:3],last[:3])
            q=r.joint_deg.copy();last=q.copy()
            if w.complete(q):break
        self.assertTrue(w.complete(q))

    def test_measured_reference_escape_rejects_new_commands(self):
        w=self.make();q=np.array([90.,25.,90.,167.9,14.,15.]);w.prepare(q)
        q[4]+=2.
        r=w.tick(q,1000000000,.02);self.assertFalse(r.accepted)
        self.assertIn(r.status,('wrist_recovery_measured_displacement','wrist_recovery_tracking_error'))

    def test_feedback_lag_does_not_accumulate_targets_and_times_out(self):
        robot=SimulatedRobot();w=self.make(robot.fk);q=np.array([0.,0.,0.,167.9,0.,0.]);w.prepare(q)
        for i in range(30):r=w.tick(q,1000000000+i*20000000,.02)
        self.assertTrue(r.accepted);self.assertEqual(r.status,'wrist_recovery_waiting_feedback')
        before=r.joint_deg.copy();r=w.tick(q,2000000000,.02)
        np.testing.assert_array_equal(r.joint_deg,before)
        self.assertEqual(w.tick(q,7000000000,.02).status,'wrist_recovery_timeout')

    def test_configuration_cannot_raise_experiment_caps(self):
        p=Path(__file__).resolve().parents[1]/'config.wrist-recovery.template.yaml'
        c=load_config(p)
        self.assertIs(c['safety']['axes_confirmed'],False)
        self.assertIs(c['safety']['emergency_stop_confirmed'],False)
        c['safety'].update(axes_confirmed=True,emergency_stop_confirmed=True)
        c['control']['fine']['axes_confirmed']=True
        validate_config(c,motion=True)
        for key,value in dict(max_retreat_deg=3.01,joint_speed_deg_s=2.01,
                max_reference_displacement_m=.00201,max_orientation_change_deg=5.01,
                max_joint_tracking_error_deg=1.01,timeout_s=5.01).items():
            bad=deepcopy(c);bad['control']['wrist_recovery'][key]=value
            with self.subTest(key=key),self.assertRaises(ValueError):validate_config(bad)
        c['control']['operator_stop_buttons']=False
        with self.assertRaises(ValueError):validate_config(c)

    def test_direct_planner_rejects_invalid_options_and_times(self):
        w=self.make();q=np.array([90.,25.,90.,167.,14.,15.]);w.prepare(q)
        for value in (0.,-1.,float('nan'),float('inf')):
            with self.assertRaises(ValueError):w.tick(q,1000000000,value)
        with self.assertRaises(ValueError):WristRecovery(w.base,w.fk,dict(max_retreat_deg=30.))


class RecoveryButtonTests(unittest.TestCase):
    def test_click_needs_release_and_eligibility_and_never_starts_movement(self):
        b=RecoveryButtons(.9)
        self.assertEqual(b.tick(sample(1,right_click=True),eligible=True),'none')
        b.tick(sample(2),eligible=True)
        self.assertEqual(b.tick(sample(3,right_click=True),eligible=False),'rejected')
        b.tick(sample(4),eligible=True)
        self.assertEqual(b.tick(sample(5,right_click=True),eligible=True),'prepare')
        b.arm();self.assertEqual(b.phase,'armed')
        self.assertEqual(b.tick(sample(6,grip=1.,right_click=True),eligible=True),'wait')
        b.tick(sample(7),eligible=True)
        self.assertEqual(b.tick(sample(8,grip=1.),eligible=True),'start')
        self.assertEqual(b.tick(sample(9),eligible=True),'stop')

    def test_moving_sticks_and_ab_cannot_be_mixed_with_recovery(self):
        for change in (dict(a=True),dict(b=True),dict(y=True),dict(trigger=1.),dict(left_axis=[.5,0.])):
            b=RecoveryButtons(.9);b.arm()
            self.assertEqual(b.tick(sample(2,**change),eligible=True),'stop')


if __name__=='__main__':unittest.main()
