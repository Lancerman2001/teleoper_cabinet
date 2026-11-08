"""SDK-free stick arbitration and bounded fine-motion planning.

Axis values are normalized controller coordinates: +x right and +y up after
the configured sign correction. Each stick contributes only its largest
absolute component. A pure right-x input changes only J6; a right-x plus a
left-stick translation is one Cartesian IK task, not two actuator writes.
The caller owns input freshness, mode/Grip gates, stops and axis transitions.
"""
from __future__ import annotations

from dataclasses import dataclass, replace
import math
import time

import numpy as np

from .math3d import Pose, angle_between, quat_multiply, quat_to_matrix
from .planner import PlanResult, ReachabilityPlanner


AXES = ("right_x", "right_y", "left_x", "left_y")


def _positive(value, name):
    if (isinstance(value, (bool, np.bool_)) or not isinstance(value, (int, float))
            or not math.isfinite(value) or value <= 0):
        raise ValueError(f"{name} must be finite and positive")
    return float(value)


def _pair(value, name):
    if isinstance(value, (list, tuple)) and any(isinstance(x, (bool, np.bool_)) for x in value):
        raise ValueError(f"{name} must contain numeric axes, not booleans")
    raw = np.asarray(value)
    if raw.shape != (2,) or raw.dtype.kind not in "iuf":
        raise ValueError(f"{name} must contain two numeric normalized axes")
    result = raw.astype(float)
    if not np.isfinite(result).all() or np.any(np.abs(result) > 1):
        raise ValueError(f"{name} axes must be finite and within [-1,1]")
    return result


def _unit_vector(value, name):
    if isinstance(value, (list, tuple)) and any(isinstance(x, (bool, np.bool_)) for x in value):
        raise ValueError(f"{name} must be a numeric unit vector")
    raw = np.asarray(value)
    if raw.shape != (3,) or raw.dtype.kind not in "iuf":
        raise ValueError(f"{name} must be a numeric unit vector")
    result = raw.astype(float)
    norm = float(np.linalg.norm(result))
    if not np.isfinite(result).all() or not np.isclose(norm, 1., atol=1e-6, rtol=0):
        raise ValueError(f"{name} must be a finite unit vector")
    return result / norm


@dataclass(frozen=True)
class FineIntent:
    axis: str | None
    value: float = 0.0

    def __post_init__(self):
        if self.axis is not None and self.axis not in AXES:
            raise ValueError("Unknown fine-control axis")
        if (isinstance(self.value, (bool, np.bool_))
                or not isinstance(self.value, (int, float))
                or not math.isfinite(self.value) or abs(self.value) > 1
                or self.axis is None and self.value != 0):
            raise ValueError("Fine intent value must be finite and within [-1,1]")


def select_dominant_axis(right_axis, left_axis, *, deadzone=.15,
                         response_exponent=2.0, axis_signs=None,
                         previous_axis=None, allowed_axes=None):
    """Select the strict maximum absolute component, with deterministic ties.

    ``axis_signs`` corrects hardware signs before semantic mapping. A previous
    axis survives only an exact tie: a larger component always wins. Rejected
    or unavailable hardware values must be handled by the caller as input loss;
    this function never replaces them with neutral defaults.
    """
    if (isinstance(deadzone, (bool, np.bool_)) or not isinstance(deadzone, (int, float))
            or not math.isfinite(deadzone) or not 0 <= deadzone < 1):
        raise ValueError("deadzone must be finite and within [0,1)")
    exponent = _positive(response_exponent, "response_exponent")
    right, left = _pair(right_axis, "right_axis"), _pair(left_axis, "left_axis")
    signs = {} if axis_signs is None else dict(axis_signs)
    if any(key not in AXES for key in signs):
        raise ValueError("Unknown axis sign key")
    for value in signs.values():
        if isinstance(value, (bool, np.bool_)) or value not in (-1, 1):
            raise ValueError("Axis signs must be -1 or +1")
    allowed = AXES if allowed_axes is None else tuple(allowed_axes)
    if len(set(allowed)) != len(allowed) or any(key not in AXES for key in allowed):
        raise ValueError("allowed_axes must contain unique fine-control axes")
    if previous_axis is not None and previous_axis not in AXES:
        raise ValueError("Unknown previous axis")
    values = dict(zip(AXES, (*right, *left)))
    if not allowed:
        return FineIntent(None)
    maximum = max(abs(values[key]) for key in allowed)
    if maximum <= deadzone:
        return FineIntent(None)
    tied = [key for key in allowed if abs(values[key]) == maximum]
    chosen = previous_axis if previous_axis in tied else tied[0]
    raw = float(values[chosen]) * signs.get(chosen, 1)
    value = math.copysign(((abs(raw) - deadzone) / (1 - deadzone)) ** exponent, raw)
    return FineIntent(chosen, value)


def select_stick_axes(right_axis, left_axis, *, deadzone=.15,
                      response_exponent=2.0, axis_signs=None, previous_axes=()):
    """Return at most one winning component per stick, right before left."""
    previous = tuple(x.axis if isinstance(x, FineIntent) else x for x in previous_axes)
    if any(key not in AXES for key in previous):
        raise ValueError("Unknown previous axis")
    result = []
    for allowed in (AXES[:2], AXES[2:]):
        prior = next((key for key in previous if key in allowed), None)
        intent = select_dominant_axis(right_axis, left_axis, deadzone=deadzone,
            response_exponent=response_exponent, axis_signs=axis_signs,
            previous_axis=prior, allowed_axes=allowed)
        if intent.axis is not None:
            result.append(intent)
    return tuple(result)


def _intents(value):
    result = (value,) if isinstance(value, FineIntent) else tuple(value)
    if any(not isinstance(x, FineIntent) for x in result):
        raise ValueError("Expected FineIntent values")
    result = tuple(x for x in result if x.axis is not None and x.value != 0)
    sides = [x.axis.split("_", 1)[0] for x in result]
    if len(sides) != len(set(sides)):
        raise ValueError("Each stick may contribute only one axis")
    return result


def velocity_command(intents, measured: Pose, *, linear_speed_m_s=.005,
                     j6_speed_deg_s=3.0, world_up_in_work=(0., 0., 1.)):
    """Return (World linear velocity, positive-J6 angular velocity).

    Positive left/right stick x means right: right-x maps to negative J6,
    left-x to negative Arm_Tip Y. Tool directions use the measured robot pose,
    with no VR mounting-axis transform. Combined translation is norm limited.
    """
    linear = _positive(linear_speed_m_s, "linear_speed_m_s")
    angular = _positive(j6_speed_deg_s, "j6_speed_deg_s")
    world_up = _unit_vector(world_up_in_work, "world_up_in_work")
    rotation = quat_to_matrix(measured.normalized().quaternion)
    velocity = np.zeros(3)
    j6_rate = 0.0
    for intent in _intents(intents):
        if intent.axis == "right_x":
            j6_rate = -intent.value * angular
        elif intent.axis == "right_y":
            velocity += intent.value * linear * rotation[:, 2]
        elif intent.axis == "left_x":
            velocity -= intent.value * linear * rotation[:, 1]
        elif intent.axis == "left_y":
            velocity += intent.value * linear * world_up
    speed = float(np.linalg.norm(velocity))
    if speed > linear:
        velocity *= linear / speed
    return velocity, j6_rate


class FinePlanner:
    """Share the existing planner's last command and all configured limits.

    Cartesian moves go through ReachabilityPlanner. Pure J6 moves use FK and
    the same joint/workspace/tracking guards plus Cartesian speed and smaller
    fine lead bounds. Pure J6 never calls IK, preserving the other five targets.
    Neither branch uses headset/controller pose or sends an actuator command.
    """

    def __init__(self, planner: ReachabilityPlanner, fk, *, linear_speed_m_s=.005,
                 j6_speed_deg_s=3.0, max_linear_speed_m_s=None,
                 max_angular_speed_deg_s=None, max_joint_velocity_deg_s=None,
                 max_joint_step_deg=None, max_position_lead_m=.002,
                 max_orientation_lead_deg=2.0, world_up_in_work=(0., 0., 1.),
                 wait_for_feedback=False):
        self.planner = planner
        if type(wait_for_feedback) is not bool:
            raise ValueError('wait_for_feedback must be a boolean')
        self.wait_for_feedback = wait_for_feedback
        self.reset_feedback_wait()
        if not callable(fk):
            raise ValueError("Fine control requires a callable forward kinematics provider")
        self.fk = fk
        self.world_up_in_work = _unit_vector(world_up_in_work, "world_up_in_work")
        # Explicitly validated fine-only rates apply to every IK/FK check in
        # one fine call, without changing the shared coarse planner's rates.
        self._limit_overrides = {}
        for name, value in (
                ("max_linear_speed_m_s", max_linear_speed_m_s),
                ("max_angular_speed_deg_s", max_angular_speed_deg_s),
                ("max_joint_velocity_deg_s", max_joint_velocity_deg_s),
                ("max_joint_step_deg", max_joint_step_deg)):
            checked = None if value is None else _positive(value, name)
            setattr(self, name, checked)
            if checked is not None:
                self._limit_overrides[name] = checked
        linear_cap = self._limit_overrides.get("max_linear_speed_m_s", planner.max_linear_speed_m_s)
        angular_cap = self._limit_overrides.get("max_angular_speed_deg_s", planner.max_angular_speed_deg_s)
        joint_cap = self._limit_overrides.get("max_joint_velocity_deg_s", planner.max_joint_velocity_deg_s)
        self.linear_speed_m_s = min(_positive(linear_speed_m_s, "linear_speed_m_s"), linear_cap)
        self.j6_speed_deg_s = min(_positive(j6_speed_deg_s, "j6_speed_deg_s"),
                                 joint_cap, angular_cap)
        self.max_position_lead_m = min(_positive(max_position_lead_m, "max_position_lead_m"),
                                       planner.max_position_lead_m)
        self.max_orientation_lead_deg = min(_positive(max_orientation_lead_deg,
                                                     "max_orientation_lead_deg"),
                                            planner.max_orientation_lead_deg)

    def reset_feedback_wait(self):
        self._feedback_wait_started_ns = None
        self._feedback_wait_signature = None

    def _lead_failure(self, pose, measured, *, planning=False):
        if not self.planner.enforce_feedback_lead:
            return None
        # Reserve feedback margin before the hard bound. A paused target can
        # wait for valid feedback; an already exceeded hard bound still stops.
        margin = .8 if planning and self.wait_for_feedback else 1.
        if np.linalg.norm(pose.position - measured.position) > self.max_position_lead_m * margin + 1e-12:
            return "position_lead_limit"
        if angle_between(pose.quaternion, measured.quaternion) > np.deg2rad(self.max_orientation_lead_deg * margin) + 1e-12:
            return "orientation_lead_limit"
        return None

    def _baseline_failure(self, measured, current):
        p = self.planner
        if np.any(current < p.lower) or np.any(current > p.upper):
            return "measured_joint_limit"
        if not p.in_workspace(measured):
            return "measured_workspace_limit"
        if np.any(p.last_joint_deg < p.lower) or np.any(p.last_joint_deg > p.upper):
            return "joint_limit"
        if not p.in_workspace(p.last_pose):
            return "workspace_limit"
        if (p.enforce_feedback_lead and
                np.max(np.abs(p.last_joint_deg - current)) > p.max_joint_tracking_error_deg):
            return "joint_tracking_error"
        return self._lead_failure(p.last_pose, measured)

    def plan(self, intent, measured: Pose, joint_deg, dt):
        if not self.wait_for_feedback:
            return self._plan_with_limits(intent, measured, joint_deg, dt)
        intents = _intents(intent)
        signature = tuple((value.axis, 1 if value.value > 0 else -1) for value in intents)
        if signature != self._feedback_wait_signature:
            self.reset_feedback_wait()
            self._feedback_wait_signature = signature
        result = self._plan_with_limits(intents, measured, joint_deg, dt)
        if result.status != 'fine_waiting_for_feedback':
            self._feedback_wait_started_ns = None
        return result

    def _plan_with_limits(self, intent, measured, joint_deg, dt):
        if not self._limit_overrides:
            return self._plan(intent, measured, joint_deg, dt)
        # Coarse and fine deliberately share one command state. The control
        # loop calls them synchronously, and all fine IK/FK checks must observe
        # the same temporary rates. Restore every changed rate on success,
        # rejection or exceptions so later coarse calls retain their limits.
        previous = {name: getattr(self.planner, name) for name in self._limit_overrides}
        try:
            for name, value in self._limit_overrides.items():
                setattr(self.planner, name, value)
            return self._plan(intent, measured, joint_deg, dt)
        finally:
            for name, value in previous.items():
                setattr(self.planner, name, value)

    def _wait_for_feedback(self, measured, current, attempts):
        p = self.planner
        failure = self._baseline_failure(measured, current)
        if failure:
            return p._reject(failure, attempts)
        if np.any(p.last_joint_deg < p.command_lower) or np.any(p.last_joint_deg > p.command_upper):
            return p._reject('joint_limit', attempts)
        actual = self.fk(p.last_joint_deg.copy()).normalized()
        failure = self._lead_failure(actual, measured)
        if failure:
            return p._reject(failure, attempts)
        if not p.in_workspace(actual) or p.intent_policy == 'bounded' and any(
                low is not None and value < low or high is not None and value > high
                for value, (low, high) in zip(actual.position, p.intent_workspace)):
            return p._reject('workspace_limit', attempts)
        now = time.monotonic_ns()
        if self._feedback_wait_started_ns is None:
            self._feedback_wait_started_ns = now
        if now - self._feedback_wait_started_ns >= 1_000_000_000:
            return p._reject('fine_feedback_wait_timeout', attempts)
        # Reuse the last validated joint target, without advancing any axis.
        # The runtime's Grip, freshness, stop and SDK gates still apply.
        return PlanResult(True, 'fine_waiting_for_feedback', p.last_pose,
                          p.last_joint_deg.copy(), 0., attempts)

    def _plan(self, intent, measured: Pose, joint_deg, dt):
        intents = _intents(intent)
        dt = min(_positive(dt, "dt"), 1 / self.planner.control_rate_hz)
        measured = measured.normalized()
        current = self.planner._joints(joint_deg)
        if not intents:
            return self.planner._reject("fine_stick_neutral")
        p = self.planner
        if p.last_pose is None or p.last_joint_deg is None:
            p.reset(measured, current)
        failure = self._baseline_failure(measured, current)
        if failure:
            return p._reject(failure)
        if len(intents) == 1 and intents[0].axis == "right_x":
            return self._plan_j6(intents[0], measured, current, dt)
        velocity, j6_rate = velocity_command(intents, measured,
            linear_speed_m_s=self.linear_speed_m_s, j6_speed_deg_s=self.j6_speed_deg_s,
            world_up_in_work=self.world_up_in_work)
        origin = p.last_pose
        baseline_joint = p.last_joint_deg.copy()
        baseline_fk = self.fk(baseline_joint.copy()).normalized()
        if not p.in_workspace(baseline_fk):
            return p._reject("workspace_limit")
        failure = self._lead_failure(baseline_fk, measured)
        if failure:
            return p._reject(failure)
        roll_axis = quat_to_matrix(measured.quaternion)[:, 2]
        attempts = 0
        search_backtracks = p.backtracks
        ik_budget = search_backtracks + 1
        status = "ik_no_solution"
        for backtrack in range(search_backtracks + 1):
            remaining = ik_budget - attempts
            if remaining <= 0:
                break
            fraction = .5 ** backtrack
            angle = np.deg2rad(j6_rate * dt * fraction)
            rotation = np.r_[math.cos(angle / 2), roll_axis * math.sin(angle / 2)]
            target = Pose(origin.position + velocity * dt * fraction,
                          quat_multiply(rotation, origin.quaternion))
            # Backtrack the complete selected movement, never clip individual
            # Cartesian coordinates into a different requested direction.
            if not p.in_workspace(target):
                status = "workspace_limit"
                continue
            if p.intent_policy == "bounded" and any(
                    low is not None and value < low or high is not None and value > high
                    for value, (low, high) in zip(target.position, p.intent_workspace)):
                status = "workspace_limit"
                continue
            status = self._lead_failure(target, measured, planning=True)
            if status:
                continue
            original_backtracks, original_policy = p.backtracks, p.pose_progress_policy
            try:
                # All fine channels form one coherent pose step. Use coupled
                # progress and share one IK budget across nominal and actual-FK
                # backtracking, instead of multiplying two nested searches.
                p.backtracks = remaining - 1
                p.pose_progress_policy = "coupled"
                result = p.plan(target, measured, current, dt)
            finally:
                p.backtracks, p.pose_progress_policy = original_backtracks, original_policy
            attempts += result.attempts
            if result.accepted:
                # IK target tolerance is not a Cartesian velocity allowance.
                # Check the actual joint target's FK against the preceding
                # joint target's FK, then commit one coherent pose/joint pair.
                try:
                    actual = self.fk(result.joint_deg.copy()).normalized()
                    status = self._lead_failure(actual, measured, planning=True)
                    if not p.in_workspace(actual):
                        status = "workspace_limit"
                    elif np.linalg.norm(actual.position - baseline_fk.position) > self.linear_speed_m_s * dt + 1e-12:
                        status = "linear_speed_limit"
                    elif angle_between(actual.quaternion, baseline_fk.quaternion) > np.deg2rad(
                            min(self.j6_speed_deg_s, p.max_angular_speed_deg_s) * dt) + 1e-12:
                        status = "angular_speed_limit"
                    if status:
                        p.last_pose, p.last_joint_deg = origin, baseline_joint.copy()
                        continue
                except Exception:
                    p.last_pose, p.last_joint_deg = origin, baseline_joint.copy()
                    raise
                p.last_pose = actual
                return replace(result, pose=actual,
                               status="backtracked" if backtrack else result.status,
                               scale=result.scale * fraction, attempts=attempts)
            status = result.status
            # The shared planner already exhausts its bounded IK backtracks.
            # Do not multiply those queries by another outer search on failure.
            break
        if self.wait_for_feedback and status in ('position_lead_limit', 'orientation_lead_limit'):
            return self._wait_for_feedback(measured, current, attempts)
        return p._reject(status or "ik_no_solution", attempts)

    def _plan_j6(self, intent, measured, current, dt):
        p = self.planner
        joints = p.last_joint_deg.copy()
        origin = self.fk(joints.copy()).normalized()
        if not p.in_workspace(origin):
            return p._reject("workspace_limit")
        failure = self._lead_failure(origin, measured)
        if failure:
            return p._reject(failure)
        step_limit = min(p.max_joint_step_deg, p.max_joint_velocity_deg_s * dt)
        requested_step = -intent.value * self.j6_speed_deg_s * dt
        status = "joint_step_limit"
        for attempt in range(p.backtracks + 1):
            fraction = .5 ** attempt
            candidate_joint = joints.copy()
            candidate_joint[5] += requested_step * fraction
            if np.any(candidate_joint < p.command_lower) or np.any(candidate_joint > p.command_upper):
                status = "joint_limit"
                continue
            if np.max(np.abs(candidate_joint - joints)) > step_limit + 1e-9:
                status = "joint_step_limit"
                continue
            if (p.enforce_feedback_lead and
                    np.max(np.abs(candidate_joint - current)) > p.max_joint_tracking_error_deg + 1e-9):
                status = "joint_tracking_error"
                continue
            candidate = self.fk(candidate_joint.copy()).normalized()
            if not p.in_workspace(candidate):
                status = "workspace_limit"
                continue
            status = self._lead_failure(candidate, measured, planning=True)
            if status:
                continue
            if np.linalg.norm(candidate.position - origin.position) > self.linear_speed_m_s * dt + 1e-12:
                status = "linear_speed_limit"
                continue
            if angle_between(candidate.quaternion, origin.quaternion) > np.deg2rad(
                    min(self.j6_speed_deg_s, p.max_angular_speed_deg_s) * dt) + 1e-12:
                status = "angular_speed_limit"
                continue
            p.last_pose, p.last_joint_deg = candidate, candidate_joint.copy()
            return PlanResult(True, "accepted" if attempt == 0 else "backtracked",
                              candidate, candidate_joint, fraction, attempt + 1)
        if self.wait_for_feedback and status in ('position_lead_limit', 'orientation_lead_limit'):
            return self._wait_for_feedback(measured, current, p.backtracks + 1)
        return p._reject(status or "joint_step_limit", p.backtracks + 1)
