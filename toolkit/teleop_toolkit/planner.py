"""Continuous command trajectories with seeded IK and bounded tracking lead."""

from __future__ import annotations

from dataclasses import dataclass
from typing import Callable

import numpy as np

from .math3d import Pose, angle_between, interpolate_pose, slerp


@dataclass(frozen=True)
class PlanResult:
    """Scales describe fractions of the independently rate-limited step.

    Translation and rotation have independent rate limits, so there is no
    single scale from the complete requested pose to the returned command.
    Independent progress reports both fractions and uses their conservative
    minimum for ``scale``. Legacy coupled results leave the new fields unset.
    """
    accepted: bool
    status: str
    pose: Pose | None
    joint_deg: np.ndarray | None
    scale: float
    attempts: int
    bounded_requested_pose: Pose | None = None
    intent_limits: tuple[str, ...] = ()
    translation_scale: float | None = None
    rotation_scale: float | None = None


class ReachabilityPlanner:
    """Only ``None`` from IK denotes geometric infeasibility; exceptions propagate.

    ``ik_backtrack_steps`` counts halvings after the first attempt. The nominal
    period caps dt, preventing a delayed host loop from permitting a larger step.
    A successful plan commits its target; callers send it immediately or stop the
    session on transmission failure. Failed attempts never commit a new target.
    Trajectory velocity is measured from the last accepted command. The live
    command-to-measurement tracking bound is independent of that per-step limit.
    A preview advances a virtual trajectory without expecting hardware feedback.
    """

    def __init__(self, ik: Callable, lower_deg, upper_deg, config: dict, *, enforce_feedback_lead: bool = True):
        self.ik = ik
        if type(enforce_feedback_lead) is not bool:
            raise ValueError("enforce_feedback_lead must be a boolean")
        self.enforce_feedback_lead = enforce_feedback_lead
        self.lower = self._joints(lower_deg)
        self.upper = self._joints(upper_deg)
        if np.any(self.lower >= self.upper):
            raise ValueError("joint lower limits must be below upper limits")
        self.config = dict(config)
        margin = self.config.get("joint_limit_margin_deg", 0.0)
        if (isinstance(margin, bool) or not isinstance(margin, (int, float))
                or not np.isfinite(margin) or not 0 <= margin <= 30):
            raise ValueError("joint_limit_margin_deg must be finite and between 0 and 30 degrees")
        self.joint_limit_margin_deg = float(margin)
        self.command_lower = self.lower + self.joint_limit_margin_deg
        self.command_upper = self.upper - self.joint_limit_margin_deg
        if np.any(self.command_lower >= self.command_upper):
            raise ValueError("joint limit margin leaves no command range")
        self.intent_policy = self.config.get("intent_policy", "hold")
        if self.intent_policy not in ("hold", "bounded"):
            raise ValueError("intent_policy must be hold or bounded")
        self.pose_progress_policy = self.config.get("pose_progress_policy", "coupled")
        if self.pose_progress_policy not in ("coupled", "independent"):
            raise ValueError("pose_progress_policy must be coupled or independent")
        defaults = {"max_linear_speed_m_s": 0.03, "max_angular_speed_deg_s": 12.0,
                    "max_joint_velocity_deg_s": 20.0, "max_joint_step_deg": 0.4,
                    "max_joint_tracking_error_deg": 5.0, "max_position_lead_m": 0.05,
                    "max_orientation_lead_deg": 20.0, "control_rate_hz": 50.0}
        for name, default in defaults.items():
            value = self.config.get(name, default)
            if isinstance(value, bool) or not np.isfinite(float(value)) or float(value) <= 0:
                raise ValueError(f"{name} must be finite and positive")
            setattr(self, name, float(value))
        backtracks = self.config.get("ik_backtrack_steps", 5)
        if isinstance(backtracks, bool) or not np.isfinite(float(backtracks)) or int(backtracks) != float(backtracks) or not 0 <= int(backtracks) <= 20:
            raise ValueError("ik_backtrack_steps must be an integer from 0 to 20")
        self.backtracks = int(backtracks)
        self.workspace = self._workspace(self.config.get("workspace", {}))
        margin = self.config.get("command_workspace_margin_m", 0)
        if (isinstance(margin, bool) or not isinstance(margin, (int, float))
                or not np.isfinite(margin) or margin < 0):
            raise ValueError("command_workspace_margin_m must be finite and nonnegative")
        self.command_workspace_margin_m = float(margin)
        self.intent_workspace = []
        for low, high in self.workspace:
            if low is not None and high is not None and high - low <= 2 * margin:
                raise ValueError("workspace width must exceed twice command_workspace_margin_m")
            self.intent_workspace.append((None if low is None else low + margin,
                                          None if high is None else high - margin))
        self.last_pose: Pose | None = None
        self.last_joint_deg: np.ndarray | None = None

    @staticmethod
    def _joints(value) -> np.ndarray:
        array = np.asarray(value, dtype=float).reshape(-1)
        if array.size != 6 or not np.all(np.isfinite(array)):
            raise ValueError("expected six finite joint angles in degrees")
        return array.copy()

    @staticmethod
    def _workspace(value) -> list[tuple[float | None, float | None]]:
        if value is None:
            value = {}
        if not isinstance(value, dict):
            raise ValueError("workspace must be a mapping")
        result = []
        for axis in ("x", "y", "z"):
            limits = value.get(axis, {})
            if not isinstance(limits, dict):
                raise ValueError(f"workspace.{axis} must be a mapping")
            low, high = limits.get("min"), limits.get("max")
            for bound in (low, high):
                if bound is not None and (isinstance(bound, bool) or not np.isfinite(float(bound))):
                    raise ValueError("workspace limits must be finite or null")
            low = None if low is None else float(low)
            high = None if high is None else float(high)
            if low is not None and high is not None and low >= high:
                raise ValueError("workspace lower limits must be below upper limits")
            result.append((low, high))
        return result

    def in_workspace(self, pose: Pose) -> bool:
        return all((low is None or value >= low) and (high is None or value <= high)
                   for value, (low, high) in zip(pose.position, self.workspace))

    def reset(self, measured: Pose, joint_deg) -> None:
        pose, joints = measured.normalized(), self._joints(joint_deg)
        self.last_pose, self.last_joint_deg = pose, joints

    @staticmethod
    def _reject(status: str, attempts: int = 0, *, bounded_requested_pose=None,
                intent_limits=()) -> PlanResult:
        return PlanResult(False, status, None, None, 0.0, attempts,
                          bounded_requested_pose, intent_limits)

    def _bounded_intent(self, requested: Pose, measured: Pose) -> tuple[Pose, tuple[str, ...]]:
        """Project input intent; never repair invalid feedback or command state.

        Input goals use an inset command box while feedback and all candidates
        retain the original hard box. If feedback starts between those boxes,
        the measured-to-goal segment stays in the hard box and allows gradual,
        rate-limited recovery inward. It need not enter the inset box in one
        tick. Rotation is clipped independently along its shortest geodesic.
        """
        limits = []
        position = requested.position.copy()
        for axis, (low, high) in enumerate(self.intent_workspace):
            if low is not None:
                position[axis] = max(low, position[axis])
            if high is not None:
                position[axis] = min(high, position[axis])
        if not np.array_equal(position, requested.position):
            limits.append("workspace")
        delta = position - measured.position
        distance = float(np.linalg.norm(delta))
        if distance > self.max_position_lead_m:
            position = measured.position + delta * (self.max_position_lead_m / distance)
            limits.append("position_lead")
        quaternion = requested.quaternion.copy()
        angle = angle_between(measured.quaternion, quaternion)
        maximum_angle = float(np.deg2rad(self.max_orientation_lead_deg))
        if angle > maximum_angle:
            quaternion = slerp(measured.quaternion, quaternion, maximum_angle / angle)
            limits.append("orientation_lead")
        return Pose(position, quaternion), tuple(limits)

    def _lead_failure(self, target: Pose, measured: Pose) -> str | None:
        # Roundoff at a projected boundary must not turn a safe endpoint into a
        # latched HOLD. The tolerance is sub-nanometre / sub-nanodegree.
        if np.linalg.norm(target.position - measured.position) > self.max_position_lead_m + 1e-12:
            return "position_lead_limit"
        if angle_between(target.quaternion, measured.quaternion) > np.deg2rad(self.max_orientation_lead_deg) + 1e-12:
            return "orientation_lead_limit"
        return None

    def _candidate_solution(self, candidate: Pose, measured: Pose,
                            current: np.ndarray, joint_step: float):
        """Apply the same guards to baseline and improvement candidates."""
        if not self.in_workspace(candidate):
            return "workspace_limit", None
        if self.enforce_feedback_lead:
            failure = self._lead_failure(candidate, measured)
            if failure is not None:
                return failure, None
        assert self.last_joint_deg is not None
        raw_solution = self.ik(candidate, self.last_joint_deg.copy())
        if raw_solution is None:
            return "ik_no_solution", None
        solution = self._joints(raw_solution)
        if np.any(solution < self.command_lower) or np.any(solution > self.command_upper):
            return "joint_limit", None
        if np.max(np.abs(solution - self.last_joint_deg)) > joint_step + 1e-9:
            return "joint_step_limit", None
        if (self.enforce_feedback_lead
                and np.max(np.abs(solution - current)) > self.max_joint_tracking_error_deg + 1e-9):
            return "joint_tracking_error", None
        return "accepted", solution

    def _independent_progress(self, origin: Pose, rate_limited: Pose, measured: Pose,
                              current: np.ndarray, joint_step: float,
                              baseline_pose: Pose, baseline_joint: np.ndarray,
                              baseline_scale: float):
        """Improve one component without reducing either baseline component.

        Search each coordinate ray from the feasible coupled baseline. Each
        ray tries its full endpoint and, if infeasible, four bisection points.
        This is a bounded local search, not an assumption that IK feasibility
        is monotone or a claim to find the global best pose. Every returned
        candidate was checked independently; the baseline remains the fallback.
        No planner state changes until the final result is chosen by ``plan``.
        """
        baseline = [baseline_scale, baseline_scale]
        if np.linalg.norm(rate_limited.position - origin.position) < 1e-12:
            baseline[0] = 1.0
        if angle_between(rate_limited.quaternion, origin.quaternion) < 1e-12:
            baseline[1] = 1.0
        best_pose, best_joint = baseline_pose, baseline_joint
        best_scales = baseline.copy()
        attempts = 0

        def evaluate(scales):
            nonlocal attempts, best_pose, best_joint, best_scales
            candidate = Pose(origin.position + scales[0] * (rate_limited.position - origin.position),
                             slerp(origin.quaternion, rate_limited.quaternion, scales[1]))
            attempts += 1
            _, solution = self._candidate_solution(candidate, measured, current, joint_step)
            if solution is None:
                return False
            if (sum(scales), min(scales)) > (sum(best_scales), min(best_scales)):
                best_pose, best_joint, best_scales = candidate, solution, scales.copy()
            return True

        for dimension in (0, 1):
            if baseline[dimension] == 1.0:
                continue
            lower, upper = baseline[dimension], 1.0
            scales = baseline.copy()
            scales[dimension] = upper
            if evaluate(scales):
                continue
            for _ in range(4):
                midpoint = (lower + upper) / 2
                scales = baseline.copy()
                scales[dimension] = midpoint
                if evaluate(scales):
                    lower = midpoint
                else:
                    upper = midpoint
        return best_pose, best_joint, best_scales, attempts

    def plan(self, requested: Pose, measured: Pose, joint_deg, dt: float) -> PlanResult:
        dt = float(dt)
        if not np.isfinite(dt) or dt <= 0:
            raise ValueError("dt must be finite and positive")
        dt = min(dt, 1 / self.control_rate_hz)
        requested, measured = requested.normalized(), measured.normalized()
        current = self._joints(joint_deg)
        if self.last_joint_deg is None or self.last_pose is None:
            self.reset(measured, current)
        assert self.last_joint_deg is not None and self.last_pose is not None
        if np.any(current < self.lower) or np.any(current > self.upper):
            return self._reject("measured_joint_limit")
        if not self.in_workspace(measured):
            return self._reject("measured_workspace_limit")
        if np.any(self.last_joint_deg < self.lower) or np.any(self.last_joint_deg > self.upper):
            return self._reject("joint_limit")
        if not self.in_workspace(self.last_pose):
            return self._reject("workspace_limit")
        if (self.enforce_feedback_lead
                and np.max(np.abs(self.last_joint_deg - current)) > self.max_joint_tracking_error_deg):
            return self._reject("joint_tracking_error")
        if self.enforce_feedback_lead:
            targets = (requested, self.last_pose) if self.intent_policy == "hold" else (self.last_pose,)
            for target in targets:
                failure = self._lead_failure(target, measured)
                if failure is not None:
                    return self._reject(failure)
        bounded_requested_pose, intent_limits = None, ()
        if self.intent_policy == "bounded":
            requested, intent_limits = self._bounded_intent(requested, measured)
            bounded_requested_pose = requested
        origin = self.last_pose
        distance = float(np.linalg.norm(requested.position - origin.position))
        angle = angle_between(requested.quaternion, origin.quaternion)
        joint_step = min(self.max_joint_step_deg, self.max_joint_velocity_deg_s * dt)
        if distance < 1e-12 and angle < 1e-12:
            # A lagging arm must keep receiving the accepted target, rather than
            # snapping the command backwards to its present measured position.
            return PlanResult(True, "at_target", origin, self.last_joint_deg.copy(), 1.0, 0,
                              bounded_requested_pose, intent_limits,
                              1.0 if self.pose_progress_policy == "independent" else None,
                              1.0 if self.pose_progress_policy == "independent" else None)
        position_fraction = min(1.0, self.max_linear_speed_m_s * dt / distance) if distance else 1.0
        rotation_fraction = min(1.0, np.deg2rad(self.max_angular_speed_deg_s) * dt / angle) if angle else 1.0
        rate_limited = Pose(origin.position + position_fraction * (requested.position - origin.position),
                            slerp(origin.quaternion, requested.quaternion, rotation_fraction))
        status = "ik_no_solution"
        for attempt in range(self.backtracks + 1):
            scale = 0.5 ** attempt
            candidate = interpolate_pose(origin, rate_limited, scale)
            status, solution = self._candidate_solution(candidate, measured, current, joint_step)
            if solution is None:
                continue
            attempts = attempt + 1
            translation_scale = rotation_scale = None
            if self.pose_progress_policy == "independent":
                candidate, solution, scales, extra = self._independent_progress(
                    origin, rate_limited, measured, current, joint_step, candidate, solution, scale)
                translation_scale, rotation_scale = scales
                scale = min(scales)
                attempts += extra
            self.last_pose, self.last_joint_deg = candidate, solution.copy()
            return PlanResult(True, "accepted" if attempt == 0 else "backtracked", candidate,
                              solution.copy(), scale, attempts,
                              bounded_requested_pose, intent_limits,
                              translation_scale, rotation_scale)
        return self._reject(status, self.backtracks + 1,
                            bounded_requested_pose=bounded_requested_pose,
                            intent_limits=intent_limits)
