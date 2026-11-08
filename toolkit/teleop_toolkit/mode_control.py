"""Optional coarse/fine controller; device IO and actuator writes stay in runtime."""
from types import SimpleNamespace
import math

import numpy as np

from .control import ControlEngine, Decision
from .fine_control import FinePlanner, select_stick_axes
from .math3d import euler_to_quat, quat_to_matrix


def refreshed_motion_controls(previous, latest):
    """Keep an observed Y edge; invalid or regressed optional input wins."""
    if not previous or not previous.get('valid') or not latest.get('valid'):
        return latest
    if latest['timestamp_ns'] < previous['timestamp_ns']:
        return dict(latest, valid=False, error='motion timestamp regressed during feedback')
    if latest['left_y'] != previous['left_y']:
        return previous
    return latest


class ModeControlEngine(ControlEngine):
    handles_stop_gate = True

    def __init__(self, config, planner, fk, *, work_frame=None):
        super().__init__(config, planner)
        self.options = config['control']['fine']
        work_pose = np.asarray((work_frame or {}).get('pose', [0.] * 6), dtype=float)
        if work_pose.shape != (6,) or not np.isfinite(work_pose).all():
            raise ValueError('Fine control requires a valid active work frame')
        world_up = quat_to_matrix(euler_to_quat(work_pose[3:])).T @ np.array([0., 0., 1.])
        self.fine_planner = FinePlanner(planner, fk,
            linear_speed_m_s=self.options.get('linear_speed_m_s', .005),
            j6_speed_deg_s=self.options.get('j6_speed_deg_s', 3.),
            max_linear_speed_m_s=self.options.get('max_linear_speed_m_s'),
            max_angular_speed_deg_s=self.options.get('max_angular_speed_deg_s'),
            max_joint_velocity_deg_s=self.options.get('max_joint_velocity_deg_s'),
            max_joint_step_deg=self.options.get('max_joint_step_deg'),
            max_position_lead_m=self.options.get('max_position_lead_m', .002),
            max_orientation_lead_deg=self.options.get('max_orientation_lead_deg', 2.),
            world_up_in_work=world_up,
            wait_for_feedback=self.options.get('wait_for_feedback', False))
        self.control_mode = 'coarse'
        self.speed_gate = None
        self.motion_controls = None
        self.fine_intents = ()
        self.stop_blocked = False
        self._motion_stamp = self._motion_progress_ns = None
        self._motion_armed = False
        self._previous_y = True
        self._wait_neutral = True
        self._fine_active = False

    def set_motion_controls(self, sample):
        self.motion_controls = sample

    def set_stop_blocked(self, blocked):
        self.stop_blocked = bool(blocked)
        if self.stop_blocked:
            self.fine_planner.reset_feedback_wait()

    def invalidate(self, reason, now_ns=None):
        self.fine_planner.reset_feedback_wait()
        self._motion_armed = False
        self._previous_y = True
        self._wait_neutral = True
        self._fine_active = False
        self.fine_intents = ()
        return super().invalidate(reason, now_ns)

    def _motion_input(self, frame, now_ns):
        sample = self.motion_controls
        try:
            if not isinstance(sample, dict) or sample.get('valid') is not True:
                raise ValueError('invalid motion input')
            stamp, received = sample['timestamp_ns'], sample['pc_read_ns']
            if (type(stamp) is not int or stamp <= 0 or type(received) is not int
                    or not 0 <= now_ns-received <= self.timeout_ns
                    or type(sample['left_y']) is not bool):
                raise ValueError('invalid motion timestamp/button')
            intents = select_stick_axes(sample['right_axis'], sample['left_axis'],
                deadzone=self.options.get('deadzone', .15),
                response_exponent=self.options.get('response_exponent', 2.),
                axis_signs=self.options.get('axis_signs'),
                previous_axes=tuple(x.axis for x in self.fine_intents))
            neutral = not intents
            if self._motion_stamp is not None and stamp < self._motion_stamp:
                self._motion_stamp = stamp
                raise ValueError('motion timestamp reset')
            fresh = stamp != self._motion_stamp
            if fresh:
                gap = (self._motion_progress_ns is not None
                       and now_ns-self._motion_progress_ns > self.timeout_ns)
                self._motion_stamp, self._motion_progress_ns = stamp, now_ns
                if gap:
                    raise ValueError('motion input gap')
            elif self._motion_progress_ns is None or now_ns-self._motion_progress_ns > self.timeout_ns:
                raise ValueError('motion timestamp stalled')
        except (KeyError, TypeError, ValueError, OverflowError):
            self._motion_armed = False
            self._previous_y = True
            return False, False, False, False, ()
        edge = False
        if fresh:
            released = (neutral and not sample['left_y']
                and frame.right_grip < self.config['control']['grip_threshold']
                and frame.right_trigger <= self.config['alignment']['trigger_off']
                and not frame.right_a and not frame.right_b)
            if not self._motion_armed:
                if released:
                    self._motion_armed = True
                    self._previous_y = False
            else:
                edge = sample['left_y'] and not self._previous_y
                self._previous_y = sample['left_y']
        return True, fresh, edge, neutral, intents

    def _switch(self, mode, snapshot, decision):
        if mode == 'fine' and self.speed_gate is not None and self.speed_gate.stage != 'faster':
            decision.status = 'speedup_stop_check_required'
            decision.events.append({'event': 'control_mode_switch_ignored',
                                    'reason': 'speedup_stop_check_required'})
            return decision
        self.fine_planner.reset_feedback_wait()
        self.control_mode = mode
        self.mapper.invalidate()
        self.trigger_down = True
        self.last_pose = None
        self.planner.reset(snapshot.pose, snapshot.joint_deg)
        self.hold_latched = False
        self._fine_active = False
        self._wait_neutral = True
        self.fine_intents = ()
        self.state = 'READY' if mode == 'fine' else 'WAIT_ALIGNMENT'
        decision.state = self.state
        decision.status = 'fine_ready' if mode == 'fine' else 'press_trigger_to_align'
        decision.events.append({'event': 'control_mode_changed', 'control_mode': mode,
            'pose': snapshot.pose.as_dict(), 'joint_deg': snapshot.joint_deg})
        return decision

    def tick(self, frame, snapshot, now_ns=None):
        import time
        now_ns = time.monotonic_ns() if now_ns is None else int(now_ns)
        valid, fresh, y_edge, neutral, intents = self._motion_input(frame, now_ns)
        grip = frame.right_grip >= self.config['control']['grip_threshold']
        may_switch = (valid and fresh and self._motion_armed and self.inputs_armed
                      and self.state != 'ACTIVE'
                      and neutral and not grip and not frame.right_a and not frame.right_b
                      and frame.right_trigger <= self.config['alignment']['trigger_off']
                      and not self.stop_blocked)
        if self.control_mode == 'coarse':
            control_frame = frame
            if self.stop_blocked and not self.hold_latched:
                control_frame = SimpleNamespace(**{**vars(frame), 'right_grip': 0., 'right_trigger': 0.})
            decision = super().tick(control_frame, snapshot, now_ns)
            if y_edge:
                if may_switch and not decision.request_stop:
                    return self._switch('fine', snapshot, decision)
                decision.events.append({'event': 'control_mode_switch_ignored', 'reason': 'release_grip_and_center_sticks'})
            return decision

        # Fine motion depends on valid, progressing controls, never on XR pose.
        try:
            stamp = frame.timestamp_ns
            if (type(stamp) is not int or stamp <= 0
                    or any(isinstance(x, bool) or not isinstance(x, (float, int))
                           or not math.isfinite(x) or not 0 <= x <= 1
                           for x in (frame.right_grip, frame.right_trigger))):
                raise ValueError()
        except (AttributeError, ValueError, TypeError):
            return self.invalidate('invalid_xr_input', now_ns)
        if not valid:
            return self.invalidate('fine_input_unavailable', now_ns)
        if self.last_stamp is not None and stamp < self.last_stamp:
            self.last_stamp, self.last_change_ns = stamp, now_ns
            return self.invalidate('xr_timestamp_restarted', now_ns)
        if self.last_stamp == stamp:
            if not self.fresh_for_command(now_ns):
                return self.invalidate('xr_timestamp_timeout', now_ns)
            return Decision(self.state, 'awaiting_new_sample', segment_id=self.segment_id)
        if self.last_change_ns is not None and now_ns-self.last_change_ns > self.timeout_ns:
            self.last_stamp, self.last_change_ns = stamp, now_ns
            return self.invalidate('xr_stream_gap', now_ns)
        self.last_stamp, self.last_change_ns = stamp, now_ns
        if not self.inputs_armed:
            if self._motion_armed and not grip and neutral and not frame.right_a and not frame.right_b:
                self.inputs_armed = True
                self.previous_a = self.previous_b = False
                self.state = 'READY'
            return Decision(self.state, 'fine_ready' if self.inputs_armed else 'release_controls_wait_for_fresh_input')
        a_edge = bool(frame.right_a and not self.previous_a)
        b_edge = bool(frame.right_b and not self.previous_b)
        self.previous_a, self.previous_b = bool(frame.right_a), bool(frame.right_b)
        was_latched = self.hold_latched
        decision = Decision(self.state, 'fine_ready', segment_id=self.segment_id)
        if y_edge and may_switch:
            return self._switch('coarse', snapshot, decision)
        if y_edge:
            decision.events.append({'event': 'control_mode_switch_ignored', 'reason': 'release_grip_and_center_sticks'})
        if self.stop_blocked:
            self._fine_active = False
            self._wait_neutral = True
            self.fine_intents = ()
            decision.state, decision.status = 'READY', 'awaiting_stop_confirmation'
        elif not grip:
            self.fine_planner.reset_feedback_wait()
            decision.state, decision.status = 'READY', 'grip_released'
            decision.request_stop = self.state == 'ACTIVE'
            self._fine_active = False
            self._wait_neutral = not neutral
            self.hold_latched = False
            self.fine_intents = ()
            self.planner.reset(snapshot.pose, snapshot.joint_deg)
        elif self.hold_latched:
            decision.state, decision.status = 'HOLD', 'release_grip_to_retry'
        elif not fresh:
            decision.status = 'awaiting_new_sample'
        elif neutral:
            self.fine_planner.reset_feedback_wait()
            decision.state, decision.status = 'READY', 'fine_stick_neutral'
            decision.request_stop = self.state == 'ACTIVE'
            self._fine_active = False
            self._wait_neutral = False
            self.fine_intents = ()
            self.planner.reset(snapshot.pose, snapshot.joint_deg)
        elif self._wait_neutral:
            decision.state, decision.status = 'READY', 'fine_center_sticks'
        else:
            if not self._fine_active:
                self.fine_planner.reset_feedback_wait()
                self.planner.reset(snapshot.pose, snapshot.joint_deg)
                self.segment_id += 1
                self._fine_active = True
                decision.events.append({'event': 'segment_start', 'segment_id': self.segment_id, 'control_mode': 'fine'})
            self.fine_intents = intents
            result = self.fine_planner.plan(intents, snapshot.pose, snapshot.joint_deg,
                                            1. / self.config['control']['rate_hz'])
            decision.plan = result
            decision.requested = result.bounded_requested_pose or result.pose
            decision.segment_id = self.segment_id
            if result.accepted:
                decision.state, decision.status = 'ACTIVE', result.status
            else:
                decision.state, decision.status = 'HOLD', result.status
                decision.request_stop = True
                self.hold_latched = True
                self._fine_active = False
                decision.events.append({'event': 'hold', 'reason': result.status, 'control_mode': 'fine'})
        self.state = decision.state
        return self._gripper_request(decision, frame, now_ns, a_edge=a_edge,
            b_edge=b_edge, was_latched=was_latched)
