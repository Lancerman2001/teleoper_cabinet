"""Trigger-defined session axes and a no-jump Grip clutch."""

from __future__ import annotations

import numpy as np

from .math3d import (Pose, angle_between, matrix_to_quat, orthogonal_matrix,
                     pose_from_xr, quat_inverse, quat_multiply, quat_to_matrix, slerp)


class SessionMapper:
    def __init__(self, axis_convention=None, tool_axes_in_controller=None,
                 scale: float = 0.5, rotation_deadband_deg: float = 1.0,
                 rotation_alpha: float = 0.25):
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
        self._rotation = self.axis_convention.copy()
        self._calibrated = False
        self.generation = 0
        self.calibration_xr_pose: Pose | None = None
        self.calibration_robot_pose: Pose | None = None
        self.controller_ref: Pose | None = None
        self.ee_ref: Pose | None = None
        self._filtered_rotation = np.array([1.0, 0.0, 0.0, 0.0])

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

    def invalidate(self) -> None:
        self.release()
        self._calibrated = False
        self._rotation = self.axis_convention.copy()
        self.calibration_xr_pose = None
        self.calibration_robot_pose = None

    def update(self, xr_pose_xyzw, grip_active: bool, measured: Pose) -> Pose | None:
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
            return robot
        delta_position = self.scale * (controller.position - self.controller_ref.position)
        delta_rotation = quat_multiply(controller.quaternion, quat_inverse(self.controller_ref.quaternion))
        if angle_between(delta_rotation, [1, 0, 0, 0]) < self.rotation_deadband_rad:
            delta_rotation = np.array([1.0, 0.0, 0.0, 0.0])
        self._filtered_rotation = slerp(self._filtered_rotation, delta_rotation, self.rotation_alpha)
        assert self.ee_ref is not None
        return Pose(self.ee_ref.position + delta_position,
                    quat_multiply(self._filtered_rotation, self.ee_ref.quaternion)).normalized()

    def calibration_record(self) -> dict:
        return {"generation": self.generation, "calibrated": self.calibrated,
                "xr_to_robot_axis_map": self.rotation.tolist(),
                "xr_reference": self.calibration_xr_pose.as_dict() if self.calibration_xr_pose else None,
                "robot_reference": self.calibration_robot_pose.as_dict() if self.calibration_robot_pose else None}
