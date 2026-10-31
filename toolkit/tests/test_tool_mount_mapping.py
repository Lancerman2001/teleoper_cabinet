"""Physical-frame regressions for the proposed TCP/gripper mount convention.

The fixture specifies a gripper mounted Rz(+90 deg) from a controller TCP and
a hand aligned with that gripper. It does not certify the real installation.
Expected motions come from movements in the physical base frame, independently
of SessionMapper's calibration formula. No SDK or device is imported.
"""
import unittest

import numpy as np

from teleop_toolkit.mapping import SessionMapper
from teleop_toolkit.math3d import Pose, matrix_to_quat, quat_to_matrix


CORRECTED_K = np.array([[0., 1., 0.], [1., 0., 0.], [0., 0., -1.]])
OLD_K = np.diag([1., -1., -1.])


def physical_rotation(axis, radians):
    """Rodrigues rotation about a named physical base axis."""
    x, y, z = np.eye(3)[axis]
    skew = np.array([[0., -z, y], [z, 0., -x], [-y, x, 0.]])
    return np.eye(3) + np.sin(radians) * skew + (1 - np.cos(radians)) * (skew @ skew)


class ToolMountMappingTests(unittest.TestCase):
    def setUp(self):
        self.tcp_rotation = (physical_rotation(2, -.7)
                             @ physical_rotation(1, .4)
                             @ physical_rotation(0, 1.1))
        self.tcp = Pose(np.array([.32, .06, .48]), matrix_to_quat(self.tcp_rotation))
        # Independent physical assembly and operator alignment assumptions.
        self.gripper_rotation = self.tcp_rotation @ physical_rotation(2, np.pi / 2)
        self.hand_rotation = self.gripper_rotation @ physical_rotation(0, np.pi).T
        self.hand_position = np.array([.4, -.2, .7])
        self.scale = .8
        self.tracking_spaces = [
            (np.eye(3), np.zeros(3)),
            (physical_rotation(2, .73) @ physical_rotation(1, -.31)
             @ physical_rotation(0, .2), np.array([1.2, -.6, .24])),
            (physical_rotation(2, -1.2) @ physical_rotation(0, .55)
             @ physical_rotation(1, .27), np.array([-.8, 1.3, -.31])),
        ]

    def raw_hand(self, position, rotation, tracking):
        # Q,t change the SDK reference space, not the hand's physical motion.
        q_world_to_tracking, offset = tracking
        quaternion = matrix_to_quat(q_world_to_tracking @ rotation)
        return np.r_[q_world_to_tracking @ position + offset,
                     quaternion[[1, 2, 3, 0]]]

    def engaged_mapper(self, tracking, *, mount=CORRECTED_K):
        mapper = SessionMapper(tool_axes_in_controller=mount, scale=self.scale,
                               rotation_deadband_deg=0, rotation_alpha=1)
        reference = self.raw_hand(self.hand_position, self.hand_rotation, tracking)
        mapper.calibrate(reference, self.tcp)
        first = mapper.update(reference, True, self.tcp)
        np.testing.assert_allclose(first.position, self.tcp.position, atol=1e-13)
        np.testing.assert_allclose(quat_to_matrix(first.quaternion), self.tcp_rotation, atol=1e-13)
        return mapper

    def translated_target(self, displacement, tracking, *, mount=CORRECTED_K):
        mapper = self.engaged_mapper(tracking, mount=mount)
        return mapper.update(self.raw_hand(self.hand_position + displacement,
                                          self.hand_rotation, tracking), True, self.tcp)

    def test_all_six_physical_base_translation_directions(self):
        for space_index, tracking in enumerate(self.tracking_spaces):
            for axis in range(3):
                for sign in (-1, 1):
                    with self.subTest(space=space_index, axis=axis, sign=sign):
                        displacement = np.eye(3)[axis] * sign * .025
                        target = self.translated_target(displacement, tracking)
                        np.testing.assert_allclose(target.position,
                            self.tcp.position + self.scale * displacement, atol=1e-13)
                        np.testing.assert_allclose(quat_to_matrix(target.quaternion),
                                                   self.tcp_rotation, atol=1e-13)

    def test_all_six_physical_base_rotation_directions(self):
        for space_index, tracking in enumerate(self.tracking_spaces):
            for axis in range(3):
                for sign in (-1, 1):
                    with self.subTest(space=space_index, axis=axis, sign=sign):
                        mapper = self.engaged_mapper(tracking)
                        delta = physical_rotation(axis, sign * .12)
                        target = mapper.update(self.raw_hand(self.hand_position,
                            delta @ self.hand_rotation, tracking), True, self.tcp)
                        np.testing.assert_allclose(quat_to_matrix(target.quaternion),
                                                   delta @ self.tcp_rotation, atol=1e-13)
                        np.testing.assert_allclose(target.position, self.tcp.position, atol=1e-13)

    def test_old_convention_turns_gripper_side_and_up_by_ninety_degrees(self):
        side = self.gripper_rotation[:, 0]
        up = self.gripper_rotation[:, 1]
        for desired, old_direction in ((side, -up), (up, side)):
            for sign in (-1, 1):
                with self.subTest(desired=desired.tolist(), sign=sign):
                    displacement = sign * .025 * desired
                    target = self.translated_target(displacement, self.tracking_spaces[1])
                    old = self.translated_target(displacement, self.tracking_spaces[1], mount=OLD_K)
                    expected = self.scale * displacement
                    np.testing.assert_allclose(target.position - self.tcp.position,
                                               expected, atol=1e-13)
                    old_step = old.position - self.tcp.position
                    np.testing.assert_allclose(old_step,
                        self.scale * sign * .025 * old_direction, atol=1e-13)
                    self.assertAlmostEqual(float(np.dot(old_step, expected)), 0, places=13)
                    self.assertGreater(np.linalg.norm(old_step - expected), .02)

    def test_forward_is_preserved_with_both_mount_conventions(self):
        forward = self.gripper_rotation[:, 2]
        np.testing.assert_allclose(forward, self.tcp_rotation[:, 2], atol=1e-13)
        for mount in (OLD_K, CORRECTED_K):
            for sign in (-1, 1):
                with self.subTest(mount=mount.tolist(), sign=sign):
                    displacement = sign * .025 * forward
                    target = self.translated_target(displacement, self.tracking_spaces[2], mount=mount)
                    np.testing.assert_allclose(target.position,
                        self.tcp.position + self.scale * displacement, atol=1e-13)

    def test_correction_is_a_proper_rotation_and_not_a_reflection(self):
        self.assertAlmostEqual(float(np.linalg.det(CORRECTED_K)), 1)
        for tracking in self.tracking_spaces:
            mapper = self.engaged_mapper(tracking)
            mapping = mapper.rotation
            self.assertAlmostEqual(float(np.linalg.det(mapping)), 1)
            np.testing.assert_allclose(mapping.T @ mapping, np.eye(3), atol=1e-13)
            np.testing.assert_allclose(np.cross(mapping[:, 0], mapping[:, 1]),
                                       mapping[:, 2], atol=1e-13)

    def test_reanchoring_after_tracking_space_restart_preserves_physical_increment(self):
        displacement = np.array([.012, -.009, .006])
        delta = physical_rotation(2, .05) @ physical_rotation(0, -.03)
        maps = []
        for tracking in self.tracking_spaces:
            mapper = self.engaged_mapper(tracking)
            maps.append(mapper.rotation)
            target = mapper.update(self.raw_hand(self.hand_position + displacement,
                delta @ self.hand_rotation, tracking), True, self.tcp)
            np.testing.assert_allclose(target.position,
                self.tcp.position + self.scale * displacement, atol=1e-13)
            np.testing.assert_allclose(quat_to_matrix(target.quaternion),
                                       delta @ self.tcp_rotation, atol=1e-13)
        self.assertFalse(np.allclose(maps[0], maps[1]))
        self.assertFalse(np.allclose(maps[1], maps[2]))


if __name__ == '__main__':
    unittest.main()
