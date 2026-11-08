"""Device-independent control decisions; actuator calls live in runtime.py."""
from __future__ import annotations

from dataclasses import dataclass, field
import time

import numpy as np

from .mapping import SessionMapper
from .math3d import angle_between, pose_from_xr


@dataclass
class Decision:
    state: str
    status: str
    requested: object = None
    plan: object = None
    gripper_position: int | None = None
    request_stop: bool = False
    events: list = field(default_factory=list)
    segment_id: int = 0


class ControlEngine:
    def __init__(self, config, planner):
        self.config, self.planner = config, planner
        control, alignment = config["control"], config["alignment"]
        self.mapper = SessionMapper(
            axis_convention=np.asarray(alignment["xr_axis_convention"]),
            tool_axes_in_controller=np.asarray(alignment["tool_axes_in_controller"]),
            scale=control["scale_factor"],
            rotation_deadband_deg=control["rotation_deadband_deg"],
            rotation_alpha=control["rotation_alpha"],
            rotation_filter=control.get("rotation_filter"),
            rate_hz=control["rate_hz"],
        )
        self.state = "WAIT_TRACKING"
        self.inputs_armed = False
        self.hold_latched = False
        self.trigger_down = True
        self.previous_a = self.previous_b = True
        self.last_stamp = self.last_change_ns = None
        self.last_pose = None
        self.last_gripper_ns = None
        self.segment_id = 0
        self.timeout_ns = int(config["safety"]["xr_timeout_ms"] * 1e6)

    def invalidate(self, reason, now_ns=None):
        was_active = self.state == "ACTIVE"
        had_calibration = self.mapper.calibrated
        self.mapper.invalidate()
        self.inputs_armed = False
        self.trigger_down = self.previous_a = self.previous_b = True
        self.hold_latched = False
        self.last_pose = None
        self.state = "WAIT_TRACKING"
        events = [{"event": "tracking_invalidated", "reason": reason,
                   "had_calibration": had_calibration}]
        if was_active:
            events.append({"event": "segment_end", "reason": reason, "segment_id": self.segment_id})
        return Decision(self.state, reason, request_stop=was_active, events=events, segment_id=self.segment_id)

    def fresh_for_command(self, now_ns):
        return self.last_change_ns is not None and 0 <= now_ns - self.last_change_ns <= self.timeout_ns

    def can_refresh_input(self, frame):
        """Never hide a reset or discontinuity already observed before IO."""
        if self.last_stamp is not None and frame.timestamp_ns < self.last_stamp:
            return False
        if self.last_pose is None or getattr(self, 'control_mode', 'coarse') == 'fine':
            return True
        current = pose_from_xr(frame.right_pose)
        safety = self.config['safety']
        return (np.linalg.norm(current.position - self.last_pose.position)
                <= safety['xr_jump_position_m']
                and np.rad2deg(angle_between(current.quaternion, self.last_pose.quaternion))
                <= safety['xr_jump_angle_deg'])

    def _gripper_request(self, decision, frame, now_ns, *, a_edge, b_edge, was_latched):
        """Apply independent A/B edges to every ready path, including alignment."""
        controls = self.config["control"]
        events = decision.events
        rate_ns = int(1e9 / controls["gripper_rate_hz"])
        rate_due = self.last_gripper_ns is None or now_ns - self.last_gripper_ns >= rate_ns
        if (a_edge or b_edge) and not controls["gripper_enabled"]:
            events.append({"event": "gripper_request_ignored", "reason": "disabled_for_this_profile"})
        if controls["gripper_enabled"] and not was_latched and not self.hold_latched:
            if frame.right_a and frame.right_b:
                if a_edge or b_edge:
                    events.append({"event": "gripper_conflict_ignored"})
            elif (a_edge or b_edge) and rate_due:
                decision.gripper_position = int(controls["gripper_open"] if a_edge else controls["gripper_close"])
                self.last_gripper_ns = now_ns
                events.append({"event": "gripper_request", "action": "open" if a_edge else "close"})
            elif a_edge or b_edge:
                events.append({"event": "gripper_rate_limited"})
        return decision

    def tick(self, frame, snapshot, now_ns=None):
        now_ns = time.monotonic_ns() if now_ns is None else int(now_ns)
        safety, controls = self.config["safety"], self.config["control"]
        arm_enabled = controls.get("arm_enabled", True)
        raw = np.asarray(frame.right_pose, dtype=float)
        try:
            pose = pose_from_xr(raw)
            values = np.asarray([frame.right_grip, frame.right_trigger], dtype=float)
            if not np.isfinite(values).all() or np.any(values < 0) or np.any(values > 1):
                raise ValueError("invalid buttons")
            if raw.shape != (7,) or isinstance(frame.timestamp_ns, bool) or int(frame.timestamp_ns) <= 0:
                raise ValueError("invalid timestamp/pose")
            if np.linalg.norm(pose.position) < 1e-10 and abs(pose.quaternion[0]) > 1 - 1e-10:
                raise ValueError("default-like pose")
        except (ValueError, TypeError, OverflowError):
            return self.invalidate("invalid_xr_input", now_ns)

        stamp = int(frame.timestamp_ns)
        first = self.last_stamp is None
        if not first and stamp < self.last_stamp:
            self.last_stamp, self.last_change_ns = stamp, now_ns
            return self.invalidate("xr_timestamp_restarted", now_ns)
        if not first and stamp == self.last_stamp:
            if not self.fresh_for_command(now_ns):
                return self.invalidate("xr_timestamp_timeout", now_ns)
            return Decision(self.state, "awaiting_new_sample", segment_id=self.segment_id)
        # A long gap cannot silently preserve calibration even when the returning
        # packet already has a new timestamp.
        if not first and self.last_change_ns is not None and now_ns - self.last_change_ns > self.timeout_ns:
            self.last_stamp, self.last_change_ns = stamp, now_ns
            return self.invalidate("xr_stream_gap", now_ns)
        self.last_stamp, self.last_change_ns = stamp, now_ns
        if self.last_pose is not None:
            position_jump = np.linalg.norm(pose.position - self.last_pose.position)
            rotation_jump = np.rad2deg(angle_between(pose.quaternion, self.last_pose.quaternion))
            if position_jump > safety["xr_jump_position_m"] or rotation_jump > safety["xr_jump_angle_deg"]:
                return self.invalidate("xr_pose_discontinuity", now_ns)
        self.last_pose = pose
        grip = frame.right_grip >= controls["grip_threshold"]
        alignment = self.config["alignment"]
        if not self.inputs_armed:
            released = not frame.right_a and not frame.right_b and (
                not arm_enabled or (not grip and frame.right_trigger <= alignment["trigger_off"]))
            if not first and released:
                self.inputs_armed = True
                self.trigger_down = self.previous_a = self.previous_b = False
                self.state = "WAIT_ALIGNMENT" if arm_enabled else "READY"
            ready_status = "press_trigger_to_align" if arm_enabled else "gripper_only_mode"
            return Decision(self.state, ready_status if self.inputs_armed else "release_controls_wait_for_fresh_input",
                            segment_id=self.segment_id)

        trigger_edge = False
        if frame.right_trigger <= alignment["trigger_off"]:
            self.trigger_down = False
        elif frame.right_trigger >= alignment["trigger_on"] and not self.trigger_down:
            self.trigger_down = trigger_edge = True
        a_edge = bool(frame.right_a and not self.previous_a)
        b_edge = bool(frame.right_b and not self.previous_b)
        self.previous_a, self.previous_b = bool(frame.right_a), bool(frame.right_b)
        events = []
        was_latched = self.hold_latched
        if arm_enabled and trigger_edge and not grip:
            was_active = self.state == "ACTIVE"
            if was_active:
                events.append({"event": "segment_end", "segment_id": self.segment_id, "reason": "realignment"})
            self.mapper.release()
            matrix = self.mapper.calibrate(raw, snapshot.pose)
            self.planner.reset(snapshot.pose, snapshot.joint_deg)
            self.hold_latched = False
            self.state = "READY"
            events.append({"event": "alignment", "generation": self.mapper.generation,
                           "xr_to_work_rotation": np.asarray(matrix).tolist(),
                           "xr_reference_xyzw": raw.tolist(), "robot_reference": snapshot.pose.as_dict(),
                           "joint_deg": np.asarray(snapshot.joint_deg).tolist()})
            decision = Decision(self.state, "aligned_release_trigger_then_grip", request_stop=was_active,
                                events=events, segment_id=self.segment_id)
            return self._gripper_request(decision, frame, now_ns, a_edge=a_edge,
                                         b_edge=b_edge, was_latched=was_latched)
        if arm_enabled and trigger_edge and grip:
            events.append({"event": "trigger_ignored", "reason": "release_grip_before_alignment"})

        was_active = self.mapper.active
        decision = Decision(self.state, "inactive", events=events, segment_id=self.segment_id)
        if not arm_enabled:
            self.mapper.release()
            self.planner.reset(snapshot.pose, snapshot.joint_deg)
            decision.state, decision.status = "READY", "gripper_only_mode"
        elif not grip:
            self.mapper.release()
            self.planner.reset(snapshot.pose, snapshot.joint_deg)
            self.hold_latched = False
            decision.state = "READY" if self.mapper.calibrated else "WAIT_ALIGNMENT"
            decision.status = "grip_released"
            decision.request_stop = self.state == "ACTIVE"
            if was_active or self.state == "ACTIVE":
                events.append({"event": "segment_end", "segment_id": self.segment_id, "reason": "grip_released"})
        elif self.hold_latched:
            decision.state, decision.status = "HOLD", "release_grip_to_retry"
        elif not self.mapper.calibrated:
            decision.state, decision.status = "WAIT_ALIGNMENT", "release_grip_then_press_trigger"
        else:
            target = self.mapper.update(raw, True, snapshot.pose,
                                        sample_timestamp_ns=stamp)
            decision.requested = target
            if not was_active:
                self.planner.reset(snapshot.pose, snapshot.joint_deg)
                self.segment_id += 1
                decision.segment_id = self.segment_id
                decision.state, decision.status = "ACTIVE", "clutch_reference"
                events.append({"event": "segment_start", "segment_id": self.segment_id,
                               "alignment_generation": self.mapper.generation})
            else:
                result = self.planner.plan(target, snapshot.pose, snapshot.joint_deg, 1.0 / controls["rate_hz"])
                decision.plan = result
                if result.accepted:
                    decision.state, decision.status = "ACTIVE", result.status
                else:
                    self.hold_latched = True
                    self.mapper.release()
                    decision.state, decision.status = "HOLD", result.status
                    decision.request_stop = True
                    events.extend([{"event": "hold", "reason": result.status, "attempts": result.attempts},
                                   {"event": "segment_end", "reason": result.status, "segment_id": self.segment_id}])
        self.state = decision.state
        return self._gripper_request(decision, frame, now_ns, a_edge=a_edge,
                                     b_edge=b_edge, was_latched=was_latched)
