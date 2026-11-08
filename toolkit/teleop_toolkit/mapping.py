"""Trigger-defined session axes and a no-jump Grip clutch."""

from __future__ import annotations

import numpy as np

from .math3d import (Pose, angle_between, matrix_to_quat, orthogonal_matrix,
                     pose_from_xr, quat_inverse, quat_multiply, quat_to_matrix, slerp)


class SessionMapper:
    def __init__(self, axis_convention=None, tool_axes_in_controller=None,
                 scale: float = 0.5, rotation_deadband_deg: float = 1.0,
                 rotation_alpha: float = 0.25, *, rotation_filter=None,
                 rate_hz: float = 50):
        self.axis_convention = orthogonal_matrix(
            np.eye(3) if axis_convention is None else axis_convention,
            proper=False, name="axis_convention")
        self.tool_axes_in_controller = orthogonal_matrix(
            np.diag([1.0, -1.0, -1.0]) if tool_axes_in_controller is None else tool_axes_in_controller,
            name="tool_axes_in_controller")
        self.scale = float(scale)
        self.rotation_deadband_rad = float(np.deg2rad(rotation_deadband_deg))
        self.rotation_alpha = float(rotation_alpha)
        if not np.isfinite(self.scale) or self.scale <= 0:
            raise ValueError("scale must be finite and positive")
        if not np.isfinite(self.rotation_deadband_rad) or self.rotation_deadband_rad < 0:
            raise ValueError("rotation_deadband_deg must be finite and nonnegative")
        if not np.isfinite(self.rotation_alpha) or not 0 < self.rotation_alpha <= 1:
            raise ValueError("rotation_alpha must be in (0, 1]")
        options = {} if rotation_filter is None else rotation_filter
        if not isinstance(options, dict):
            raise ValueError("rotation_filter must be a mapping")
        self.adaptive_rotation = options.get("adaptive", False)
        if type(self.adaptive_rotation) is not bool:
            raise ValueError("rotation_filter.adaptive must be a boolean")
        self.rotation_speed_coefficient = options.get("speed_coefficient", .1)
        self.rotation_derivative_cutoff = options.get("derivative_cutoff_hz", 1.)
        for name, value, low, high in (
                ("rate_hz", rate_hz, 0, 100),
                ("speed_coefficient", self.rotation_speed_coefficient, 0, 1),
                ("derivative_cutoff_hz", self.rotation_derivative_cutoff, .1, 20)):
            if (isinstance(value, bool) or not isinstance(value, (int, float))
                    or not np.isfinite(value) or not low <= value <= high
                    or name == "rate_hz" and value == 0):
                raise ValueError(f"rotation filter {name} is invalid")
        self.nominal_dt = 1. / rate_hz
        self._rotation = self.axis_convention.copy()
        self._calibrated = False
        self.generation = 0
        self.calibration_xr_pose: Pose | None = None
        self.calibration_robot_pose: Pose | None = None
        self.controller_ref: Pose | None = None
        self.ee_ref: Pose | None = None
        self._filtered_rotation = np.array([1.0, 0.0, 0.0, 0.0])
        self._rotation_velocity = np.zeros(3)
        self._previous_delta_rotation = self._filtered_rotation.copy()
        self._rotation_stamp_ns = None

    @property
    def calibrated(self) -> bool:
        return self._calibrated

    @property
    def active(self) -> bool:
        return self.controller_ref is not None

    @property
    def rotation(self) -> np.ndarray:
        return self._rotation.copy()

    def calibrate(self, xr_pose_xyzw, measured: Pose) -> np.ndarray:
        if self.active:
            raise ValueError("release Grip before calibrating session axes")
        controller = pose_from_xr(xr_pose_xyzw)
        robot = measured.normalized()
        c = self.axis_convention
        normalized_controller_rotation = c @ quat_to_matrix(controller.quaternion) @ c.T
        session_rotation = (quat_to_matrix(robot.quaternion)
                            @ self.tool_axes_in_controller.T
                            @ normalized_controller_rotation.T)
        axis_map = orthogonal_matrix(session_rotation @ c, proper=False, name="session axis map")
        self._rotation = axis_map
        self._calibrated = True
        self.calibration_xr_pose = controller
        self.calibration_robot_pose = robot
        self.generation += 1
        self.release()
        return self.rotation

    def release(self) -> None:
        self.controller_ref = None
        self.ee_ref = None
        self._filtered_rotation = np.array([1.0, 0.0, 0.0, 0.0])
        self._rotation_velocity = np.zeros(3)
        self._previous_delta_rotation = self._filtered_rotation.copy()
        self._rotation_stamp_ns = None

    def invalidate(self) -> None:
        self.release()
        self._calibrated = False
        self._rotation = self.axis_convention.copy()
        self.calibration_xr_pose = None
        self.calibration_robot_pose = None

    def _rotation_weight(self, delta_rotation, sample_timestamp_ns):
        if not self.adaptive_rotation:
            return self.rotation_alpha
        dt = self.nominal_dt
        if sample_timestamp_ns is not None:
            if (isinstance(sample_timestamp_ns, (bool, np.bool_))
                    or not isinstance(sample_timestamp_ns, (int, np.integer))
                    or sample_timestamp_ns <= 0):
                raise ValueError("rotation sample timestamp must be a positive integer")
            if self._rotation_stamp_ns is not None:
                dt = (sample_timestamp_ns - self._rotation_stamp_ns) / 1e9
                if dt <= 0:
                    raise ValueError("rotation sample timestamp must advance")
            self._rotation_stamp_ns = int(sample_timestamp_ns)
        else:
            self._rotation_stamp_ns = None
        # Differentiate on SO(3), never quaternion components or Euler angles.
        # A signed vector derivative prevents alternating noise from looking
        # like a sustained high rotation speed. q and -q remain equivalent.
        delta = quat_multiply(delta_rotation, quat_inverse(self._previous_delta_rotation))
        if delta[0] < 0:
            delta = -delta
        norm = float(np.linalg.norm(delta[1:]))
        velocity = np.zeros(3) if norm < 1e-12 else (
            np.rad2deg(2 * np.arctan2(norm, delta[0])) * delta[1:] / (norm * dt))
        derivative_weight = -np.expm1(-2 * np.pi * self.rotation_derivative_cutoff * dt)
        self._rotation_velocity += derivative_weight * (velocity - self._rotation_velocity)
        self._previous_delta_rotation = delta_rotation.copy()
        if self.rotation_alpha == 1:
            return 1.
        # Preserve the configured alpha at the nominal period when stationary,
        # then raise the cutoff as filtered angular velocity increases.
        base_cutoff = -np.log1p(-self.rotation_alpha) / (2 * np.pi * self.nominal_dt)
        cutoff = base_cutoff + self.rotation_speed_coefficient * np.linalg.norm(self._rotation_velocity)
        return float(-np.expm1(-2 * np.pi * cutoff * dt))

    def update(self, xr_pose_xyzw, grip_active: bool, measured: Pose, *,
               sample_timestamp_ns=None) -> Pose | None:
        if not grip_active:
            self.release()
            return None
        if not self.calibrated:
            return None
        robot = measured.normalized()
        raw = pose_from_xr(xr_pose_xyzw)
        controller = Pose(self._rotation @ raw.position,
                          matrix_to_quat(self._rotation @ quat_to_matrix(raw.quaternion) @ self._rotation.T))
        if self.controller_ref is None:
            self.controller_ref = controller.normalized()
            self.ee_ref = robot
            self._filtered_rotation = np.array([1.0, 0.0, 0.0, 0.0])
            self._rotation_stamp_ns = sample_timestamp_ns
            return robot
        delta_position = self.scale * (controller.position - self.controller_ref.position)
        delta_rotation = quat_multiply(controller.quaternion, quat_inverse(self.controller_ref.quaternion))
        if angle_between(delta_rotation, [1, 0, 0, 0]) < self.rotation_deadband_rad:
            delta_rotation = np.array([1.0, 0.0, 0.0, 0.0])
        weight = self._rotation_weight(delta_rotation, sample_timestamp_ns)
        self._filtered_rotation = slerp(self._filtered_rotation, delta_rotation, weight)
        assert self.ee_ref is not None
        return Pose(self.ee_ref.position + delta_position,
                    quat_multiply(self._filtered_rotation, self.ee_ref.quaternion)).normalized()

    def calibration_record(self) -> dict:
        return {"generation": self.generation, "calibrated": self.calibrated,
                "xr_to_robot_axis_map": self.rotation.tolist(),
                "xr_reference": self.calibration_xr_pose.as_dict() if self.calibration_xr_pose else None,
                "robot_reference": self.calibration_robot_pose.as_dict() if self.calibration_robot_pose else None}
