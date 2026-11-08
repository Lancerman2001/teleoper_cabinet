"""Small wrist-only retreat, checked with caller-provided FK; never sends IO.

The reference point is the configured tool origin, not an unmeasured gripper
contact point. J1..J3 remain fixed. The entire path and every live measured
sample are checked relative to the initial reference, not relative to a moving
anchor. No IK branch switch, joint wrap, automatic homing or obstacle claim.
"""
from dataclasses import dataclass
import math

import numpy as np

from .math3d import angle_between
from .planner import PlanResult


DEFAULTS = dict(warning_margin_deg=12., max_retreat_deg=3.,
    joint_speed_deg_s=2., max_reference_displacement_m=.002,
    max_orientation_change_deg=5., max_joint_tracking_error_deg=1., timeout_s=5.)


class RecoveryButtons:
    def __init__(self, grip_threshold, deadzone=.15, trigger_off=.2):
        self.grip_threshold=grip_threshold;self.deadzone=deadzone
        self.trigger_off=trigger_off
        self.phase='idle';self.stamp=None;self.click_up=False;self.release=False

    def neutral(self, sample):
        return (sample['trigger']<=self.trigger_off and not any(sample[k] for k in ('a','b','y','left_click'))
            and all(abs(v)<=self.deadzone for k in ('left_axis','right_axis') for v in sample[k]))

    def permitted(self, sample):
        return (sample.get('valid') is True and self.neutral(sample)
            and sample['grip']>=self.grip_threshold and not sample['right_click'])

    def tick(self, sample, *, eligible):
        fresh=sample['timestamp_ns']!=self.stamp;self.stamp=sample['timestamp_ns']
        edge=fresh and sample['right_click'] and self.click_up
        if fresh:self.click_up=not sample['right_click']
        if self.phase=='idle':
            if edge:return 'prepare' if eligible and self.neutral(sample) and sample['grip']<self.grip_threshold else 'rejected'
            return 'none'
        if not self.neutral(sample):return 'stop'
        if self.phase=='armed':
            if fresh and not sample['right_click'] and sample['grip']<self.grip_threshold:self.release=True
            if fresh and self.release and self.permitted(sample):self.phase='active';return 'start'
            return 'wait'
        return 'run' if self.permitted(sample) else 'stop'

    def arm(self):self.phase='armed';self.release=False

    def cancel(self):self.phase='idle';self.release=self.click_up=False


@dataclass
class WristPath:
    start: np.ndarray
    target: np.ndarray
    anchor: object
    duration_s: float
    max_reference_displacement_m: float
    max_orientation_change_deg: float


class WristRecovery:
    def __init__(self, planner, fk, options=None):
        self.base = getattr(planner, 'planner', planner)
        self.fk = fk
        self.options = dict(DEFAULTS, **(options or {}))
        for key, maximum in dict(DEFAULTS, warning_margin_deg=20.).items():
            value=self.options[key]
            if (isinstance(value,bool) or not isinstance(value,(int,float))
                    or not math.isfinite(value) or not 0<value<=maximum):
                raise ValueError('Invalid bounded wrist option: '+key)
        self.path = None
        self.last = None
        self.progress = 0.
        self.started_ns = None
        self.status = 'wrist_recovery_idle'

    def near_limit(self, q):
        return min(q[3]-self.base.command_lower[3],self.base.command_upper[3]-q[3]) <= self.options['warning_margin_deg']

    def _valid_point(self, q, anchor, *, soft=False):
        if (not np.isfinite(q).all() or np.any(q<self.base.command_lower-1e-9)
                or np.any(q>self.base.command_upper+1e-9)):
            return False,None
        pose=self.fk(q).normalized()
        margin=.8 if soft else 1.
        valid=(self.base.in_workspace(pose)
            and np.linalg.norm(pose.position-anchor.position) <= margin*self.options['max_reference_displacement_m']+1e-10
            and np.rad2deg(angle_between(pose.quaternion,anchor.quaternion)) <= margin*self.options['max_orientation_change_deg']+1e-8)
        return valid,pose

    def prepare(self, joints):
        q=np.asarray(joints,dtype=float).copy()
        if q.shape!=(6,) or not np.isfinite(q).all():raise ValueError('Six finite measured joints required')
        self.path=None;self.last=None;self.progress=0.;self.started_ns=None
        self.status='wrist_recovery_no_safe_path'
        if not self.near_limit(q):self.status='wrist_recovery_not_near_limit';return None
        anchor=self.fk(q).normalized()
        if not self._valid_point(q,anchor)[0]:return None
        lower,upper=self.base.command_lower,self.base.command_upper
        direction=-1. if upper[3]-q[3] <= q[3]-lower[3] else 1.
        maximum=min(self.options['max_retreat_deg'],(upper[3]-lower[3])/2)
        # Search progressively smaller retreats. The smallest allowed motion
        # is 0.25 degree; otherwise remain stopped instead of improvising.
        for retreat in np.linspace(maximum,.25,12):
            target=q.copy();target[3]+=direction*retreat;target[5]-=direction*retreat
            if target[5]<lower[5] or target[5]>upper[5]:continue
            # Small J5 adjustment selected by geometry, never a fixed sign rule.
            candidates=np.linspace(max(lower[4],q[4]-2.),min(upper[4],q[4]+2.),41)
            def cost(value):
                trial=target.copy();trial[4]=value
                p=self.fk(trial).normalized()
                return float(np.linalg.norm(p.position-anchor.position)**2)
            best=min(candidates,key=cost)
            # Retain the original J5 when it is as good (e.g. a synthetic wrist).
            if cost(q[4]) <= cost(best)+1e-16:best=q[4]
            target[4]=best
            valid=True;max_pos=max_angle=0.
            for fraction in np.linspace(0.,1.,65):
                trial=q+fraction*(target-q);ok,p=self._valid_point(trial,anchor,soft=True)
                if not ok:valid=False;break
                max_pos=max(max_pos,float(np.linalg.norm(p.position-anchor.position)))
                max_angle=max(max_angle,float(np.rad2deg(angle_between(p.quaternion,anchor.quaternion))))
            if not valid:continue
            speed=min(self.options['joint_speed_deg_s'],self.base.max_joint_velocity_deg_s)
            duration=max(float(np.max(np.abs(target-q)))/speed,
                max_pos/min(.005,self.base.max_linear_speed_m_s),
                max_angle/min(4.,self.base.max_angular_speed_deg_s))
            self.path=WristPath(q,target,anchor,max(duration,.02),max_pos,max_angle)
            self.last=q.copy();self.status='wrist_recovery_armed'
            return self.path
        return None

    def reject(self, reason):
        self.status=reason
        return PlanResult(False,reason,None,None,0.,0)

    def tick(self, measured, now_ns, dt):
        if self.path is None:return self.reject('wrist_recovery_no_safe_path')
        if type(now_ns) is not int or now_ns<0 or not math.isfinite(float(dt)) or dt<=0:
            raise ValueError('Positive finite recovery dt and monotonic integer time required')
        if self.started_ns is not None and now_ns<self.started_ns:
            return self.reject('wrist_recovery_clock_regressed')
        q=np.asarray(measured,dtype=float)
        if q.shape!=(6,) or not np.isfinite(q).all():return self.reject('wrist_recovery_invalid_feedback')
        if self.started_ns is None:self.started_ns=now_ns
        if now_ns-self.started_ns > self.options['timeout_s']*1e9:return self.reject('wrist_recovery_timeout')
        if not self._valid_point(q,self.path.anchor)[0]:return self.reject('wrist_recovery_measured_displacement')
        if np.max(np.abs(q[:3]-self.path.start[:3])) > .1:return self.reject('wrist_recovery_fixed_joint_drift')
        if np.max(np.abs(self.last-q)) > self.options['max_joint_tracking_error_deg']:
            return self.reject('wrist_recovery_tracking_error')
        # Do not accumulate a path ahead of a lagging arm. Re-send only the last
        # checked target; feedback timeout still ends the recovery.
        waiting=np.max(np.abs(self.last-q))>.1
        dt=min(float(dt),1./self.base.control_rate_hz)
        next_progress=self.progress if waiting else min(1.,self.progress+dt/self.path.duration_s)
        candidate=self.path.start+next_progress*(self.path.target-self.path.start)
        ok,pose=self._valid_point(candidate,self.path.anchor)
        if not ok:return self.reject('wrist_recovery_path_displacement')
        last_pose=self.fk(self.last).normalized()
        step=min(self.base.max_joint_step_deg,self.base.max_joint_velocity_deg_s*dt,
                 self.options['joint_speed_deg_s']*dt)
        if np.max(np.abs(candidate-self.last))>step+1e-8:return self.reject('wrist_recovery_joint_step')
        if np.linalg.norm(pose.position-last_pose.position)>min(.005,self.base.max_linear_speed_m_s)*dt+1e-8:
            return self.reject('wrist_recovery_linear_speed')
        if np.rad2deg(angle_between(pose.quaternion,last_pose.quaternion))>min(4.,self.base.max_angular_speed_deg_s)*dt+1e-7:
            return self.reject('wrist_recovery_angular_speed')
        if self.base.enforce_feedback_lead and self.base._lead_failure(pose,self.fk(q).normalized()):
            return self.reject('wrist_recovery_feedback_lead')
        self.progress=next_progress;self.last=candidate.copy()
        self.status='wrist_recovery_waiting_feedback' if waiting else 'wrist_recovery_running'
        return PlanResult(True,self.status,pose,candidate,1.,0)

    def complete(self, measured):
        return self.path is not None and self.progress>=1. and np.max(np.abs(np.asarray(measured)-self.path.target))<=.1
