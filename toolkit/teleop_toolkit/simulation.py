"""Explicitly synthetic devices for offline end-to-end verification."""
from __future__ import annotations

from types import SimpleNamespace
import time

import numpy as np

from .math3d import Pose, matrix_to_quat, pose_from_controller, quat_to_matrix


class SimulatedRobot:
    def __init__(self, motion_enabled=True):
        self.motion_enabled = motion_enabled
        self.joint_deg = np.zeros(6)
        self.lower_deg, self.upper_deg = np.full(6, -170.0), np.full(6, 170.0)
        self.gripper_position = 1000
        self.arm_tx = self.gripper_tx = self.stop_count = 0
        self.closed = False
        self.force_no_solution = False

    def connect(self):
        return {"simulation": True, "model": "synthetic linear robot; not RealMan kinematics",
                "active_work_frame": {"name": "SIM_WORK"}, "active_tool_frame": {"name": "SIM_TOOL"}}

    def fk(self, joint_deg):
        q = np.asarray(joint_deg)
        return pose_from_controller([*(np.array([0.35, 0.0, 0.35]) + q[:3] * 0.01), *np.deg2rad(q[3:])])

    def read(self, now_ns=None):
        now_ns = time.monotonic_ns() if now_ns is None else now_ns
        return SimpleNamespace(joint_deg=self.joint_deg.copy(), pose=self.fk(self.joint_deg),
                               gripper={"actpos": self.gripper_position, "sampled_at_monotonic_ns": now_ns},
                               read_started_ns=now_ns, read_finished_ns=now_ns)

    def solve_ik(self, pose, seed_deg):
        if self.force_no_solution or pose.position[0] > 0.38:
            return None
        matrix = quat_to_matrix(pose.quaternion)
        rpy = np.array([np.arctan2(matrix[2, 1], matrix[2, 2]),
                        np.arctan2(-matrix[2, 0], np.hypot(matrix[0, 0], matrix[1, 0])),
                        np.arctan2(matrix[1, 0], matrix[0, 0])])
        return np.r_[(pose.position - [0.35, 0, 0.35]) / 0.01, np.rad2deg(rpy)]

    def send_joint(self, joint_deg):
        if not self.motion_enabled:
            raise RuntimeError("simulation dry-run actuator blocked")
        self.joint_deg = np.asarray(joint_deg).copy()
        self.arm_tx += 1

    def send_pose(self, pose):
        q = self.solve_ik(pose, self.joint_deg)
        if q is None:
            raise RuntimeError("synthetic no-solution")
        self.send_joint(q)

    def set_gripper(self, position):
        if not self.motion_enabled:
            raise RuntimeError("simulation dry-run actuator blocked")
        self.gripper_position = position
        self.gripper_tx += 1

    def stop(self):
        if not self.motion_enabled:
            raise RuntimeError("simulation dry-run actuator blocked")
        self.stop_count += 1

    def close(self):
        self.closed = True


def demo_frames(config, steps=240):
    q0 = matrix_to_quat(np.asarray(config["alignment"]["tool_axes_in_controller"], dtype=float).T)
    for index in range(steps):
        position = np.array([0.2, 0.5, -0.3])
        grip = 1.0 if 20 <= index < 80 or 100 <= index < 145 or 180 <= index < 220 else 0.0
        trigger = 1.0 if index in (10, 90, 160) else 0.0
        if 20 <= index < 80:
            position[0] += (index - 20) * 0.0015
        elif 100 <= index < 145:
            position[0] -= (index - 100) * 0.0004
        elif index >= 150:
            position += [0.7, -0.3, 0.2]
            if 180 <= index < 220:
                position[0] -= (index - 180) * 0.0003
        # Simulate a fresh source epoch after application restart at step 150.
        stamp = (index + 1 if index < 150 else index - 149) * 20_000_000
        yield index, SimpleNamespace(timestamp_ns=stamp, right_pose=np.r_[position, q0[1:], q0[0]],
                                     right_grip=grip, right_trigger=trigger,
                                     right_a=index == 35, right_b=index == 55)
