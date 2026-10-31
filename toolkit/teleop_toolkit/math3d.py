"""Small, dependency-free rigid-pose helpers.

Positions are metres and internal quaternions are ``[w, x, y, z]``.
This module never imports an SDK or opens a device.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Any

import numpy as np


def quat_normalize(value: Any) -> np.ndarray:
    q = np.asarray(value, dtype=float).reshape(4)
    norm = float(np.linalg.norm(q))
    if not np.all(np.isfinite(q)) or not np.isfinite(norm) or norm < 1e-12:
        raise ValueError("quaternion must contain four finite values and be non-zero")
    return q / norm


def quat_multiply(left: Any, right: Any) -> np.ndarray:
    aw, ax, ay, az = quat_normalize(left)
    bw, bx, by, bz = quat_normalize(right)
    return quat_normalize([
        aw * bw - ax * bx - ay * by - az * bz,
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
    ])


def quat_inverse(value: Any) -> np.ndarray:
    w, x, y, z = quat_normalize(value)
    return np.array([w, -x, -y, -z])


def quat_to_matrix(value: Any) -> np.ndarray:
    w, x, y, z = quat_normalize(value)
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def orthogonal_matrix(value: Any, *, proper: bool = True, name: str = "rotation") -> np.ndarray:
    matrix = np.asarray(value, dtype=float)
    if matrix.shape != (3, 3) or not np.all(np.isfinite(matrix)):
        raise ValueError(f"{name} must be a finite 3x3 matrix")
    determinant = float(np.linalg.det(matrix))
    expected = determinant if proper else abs(determinant)
    if not np.allclose(matrix.T @ matrix, np.eye(3), atol=1e-6, rtol=0) or not np.isclose(expected, 1.0, atol=1e-6, rtol=0):
        kind = "proper rotation" if proper else "orthogonal axis convention"
        raise ValueError(f"{name} must be a {kind}")
    return matrix.copy()


def matrix_to_quat(value: Any) -> np.ndarray:
    m = orthogonal_matrix(value)
    trace = float(np.trace(m))
    if trace > 0:
        s = np.sqrt(trace + 1) * 2
        result = [s / 4, (m[2, 1] - m[1, 2]) / s, (m[0, 2] - m[2, 0]) / s, (m[1, 0] - m[0, 1]) / s]
    else:
        axis = int(np.argmax(np.diag(m)))
        if axis == 0:
            s = np.sqrt(max(0.0, 1 + m[0, 0] - m[1, 1] - m[2, 2])) * 2
            result = [(m[2, 1] - m[1, 2]) / s, s / 4, (m[0, 1] + m[1, 0]) / s, (m[0, 2] + m[2, 0]) / s]
        elif axis == 1:
            s = np.sqrt(max(0.0, 1 + m[1, 1] - m[0, 0] - m[2, 2])) * 2
            result = [(m[0, 2] - m[2, 0]) / s, (m[0, 1] + m[1, 0]) / s, s / 4, (m[1, 2] + m[2, 1]) / s]
        else:
            s = np.sqrt(max(0.0, 1 + m[2, 2] - m[0, 0] - m[1, 1])) * 2
            result = [(m[1, 0] - m[0, 1]) / s, (m[0, 2] + m[2, 0]) / s, (m[1, 2] + m[2, 1]) / s, s / 4]
    return quat_normalize(result)


def angle_between(left: Any, right: Any) -> float:
    """Return the shortest relative orientation angle in radians."""
    delta = quat_multiply(left, quat_inverse(right))
    return 2.0 * float(np.arctan2(np.linalg.norm(delta[1:]), abs(delta[0])))


def slerp(start: Any, end: Any, fraction: float) -> np.ndarray:
    t = float(fraction)
    if not np.isfinite(t) or not 0 <= t <= 1:
        raise ValueError("interpolation fraction must be finite and in [0, 1]")
    a, b = quat_normalize(start), quat_normalize(end)
    dot = float(np.dot(a, b))
    if dot < 0:
        b, dot = -b, -dot
    dot = float(np.clip(dot, -1, 1))
    if dot > 0.9995:
        return quat_normalize(a + t * (b - a))
    theta = float(np.arccos(dot))
    return quat_normalize((np.sin((1 - t) * theta) * a + np.sin(t * theta) * b) / np.sin(theta))


@dataclass(frozen=True)
class Pose:
    position: np.ndarray
    quaternion: np.ndarray

    def normalized(self) -> "Pose":
        position = np.asarray(self.position, dtype=float).reshape(3)
        if not np.all(np.isfinite(position)):
            raise ValueError("position must contain three finite values")
        return Pose(position.copy(), quat_normalize(self.quaternion))

    def as_dict(self) -> dict[str, list[float]]:
        pose = self.normalized()
        return {"position_m": pose.position.tolist(), "quaternion_wxyz": pose.quaternion.tolist()}


def interpolate_pose(start: Pose, end: Pose, fraction: float) -> Pose:
    a, b = start.normalized(), end.normalized()
    t = float(fraction)
    rotation = slerp(a.quaternion, b.quaternion, t)
    return Pose(a.position + t * (b.position - a.position), rotation)


def euler_to_quat(value: Any) -> np.ndarray:
    """Convert RealMan roll/pitch/yaw radians (Rz @ Ry @ Rx)."""
    euler = np.asarray(value, dtype=float).reshape(3)
    if not np.all(np.isfinite(euler)):
        raise ValueError("Euler angles must be finite")
    x, y, z = euler / 2
    cx, cy, cz = np.cos([x, y, z])
    sx, sy, sz = np.sin([x, y, z])
    return quat_normalize([cx * cy * cz + sx * sy * sz, sx * cy * cz - cx * sy * sz,
                           cx * sy * cz + sx * cy * sz, cx * cy * sz - sx * sy * cz])


def quat_to_euler(value: Any) -> np.ndarray:
    """Convert a quaternion to roll/pitch/yaw radians for SDK frame setup."""
    w, x, y, z = quat_normalize(value)
    return np.array([np.arctan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y)),
                     np.arcsin(np.clip(2 * (w * y - z * x), -1, 1)),
                     np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))])


def pose_from_controller(raw: Any) -> Pose:
    if isinstance(raw, Pose):
        return raw.normalized()
    if isinstance(raw, dict):
        if "position_m" in raw and "quaternion_wxyz" in raw:
            return Pose(raw["position_m"], raw["quaternion_wxyz"]).normalized()
        position, quaternion = raw.get("position"), raw.get("quaternion")
        if isinstance(position, dict) and isinstance(quaternion, dict):
            return Pose([position[k] for k in ("x", "y", "z")], [quaternion[k] for k in ("w", "x", "y", "z")]).normalized()
        if isinstance(position, dict) and isinstance(raw.get("euler"), dict):
            return Pose([position[k] for k in ("x", "y", "z")], euler_to_quat([raw["euler"][k] for k in ("rx", "ry", "rz")])).normalized()
        raise ValueError("controller pose dictionary must contain position and quaternion or Euler fields")
    values = np.asarray(raw, dtype=float).reshape(-1)
    if values.size == 6:
        return Pose(values[:3], euler_to_quat(values[3:])).normalized()
    if values.size == 7:
        return Pose(values[:3], values[3:]).normalized()
    raise ValueError("controller pose must have six Euler or seven quaternion elements")


def pose_from_xr(raw: Any) -> Pose:
    values = np.asarray(raw, dtype=float).reshape(7)
    return Pose(values[:3], values[[6, 3, 4, 5]]).normalized()
