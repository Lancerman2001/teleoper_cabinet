"""Coarse/fine state and input integration using synthetic kinematics only."""
from copy import deepcopy
from types import SimpleNamespace
import unittest

import numpy as np

from teleop_toolkit.config import load_config
from teleop_toolkit.math3d import quat_to_matrix
from teleop_toolkit.mode_control import ModeControlEngine
from teleop_toolkit.planner import ReachabilityPlanner
from teleop_toolkit.simulation import SimulatedRobot


class Trial:
    def __init__(self, joints=None):
        self.config = deepcopy(load_config())
        self.config["control"]["fine"] = dict(enabled=True, axes_confirmed=True,
            deadzone=.15, response_exponent=2., linear_speed_m_s=.005,
            j6_speed_deg_s=3., max_position_lead_m=.002, max_orientation_lead_deg=2.)
        self.robot = SimulatedRobot()
        if joints is not None:
            self.robot.joint_deg = np.asarray(joints, dtype=float)
        self.ik_calls = []
        def ik(pose, seed):
            self.ik_calls.append((pose, np.asarray(seed).copy()))
            return self.robot.solve_ik(pose, seed)
        options = dict(self.config["safety"], control_rate_hz=50)
        self.planner = ReachabilityPlanner(ik, self.robot.lower_deg, self.robot.upper_deg, options)
        self.engine = ModeControlEngine(self.config, self.planner, self.robot.fk)
        self.now = 1_000_000_000
        self.source_stamp = 100_000_000
        self.last_frame = self.last_decision = self.last_motion = None

    def step(self, *, grip=0., trigger=0., a=False, b=False, y=False,
             right=(0., 0.), left=(0., 0.), pose=None, valid=True,
             motion_stamp=None, frame_stamp=None, age_ns=0, elapsed_ns=20_000_000,
             apply=False):
        self.now += elapsed_ns
        self.source_stamp += elapsed_ns
        frame = SimpleNamespace(timestamp_ns=self.source_stamp if frame_stamp is None else frame_stamp,
            right_pose=np.asarray([.2, .5, -.3, 0., 0., 0., 1.] if pose is None else pose),
            right_grip=grip, right_trigger=trigger, right_a=a, right_b=b)
        motion = dict(valid=valid,
            timestamp_ns=self.source_stamp if motion_stamp is None else motion_stamp,
            pc_read_ns=self.now-age_ns, right_axis=right, left_axis=left, left_y=y)
        self.engine.set_motion_controls(motion)
        decision = self.engine.tick(frame, self.robot.read(self.now), now_ns=self.now)
        if apply and decision.plan is not None and decision.plan.accepted:
            self.robot.send_joint(decision.plan.joint_deg)
        self.last_frame, self.last_motion, self.last_decision = frame, motion, decision
        return decision

    def arm_coarse_inputs(self):
        self.step()
        self.step()
        assert self.engine.inputs_armed

    def enter_fine(self):
        self.arm_coarse_inputs()
        decision = self.step(y=True)
        assert self.engine.control_mode == "fine"
        assert decision.status == "fine_ready"
        # A real centered sample after engaging Grip establishes fine intent.
        self.step(grip=1., y=False)
        return self


class ModeControlTests(unittest.TestCase):
    def test_world_up_is_transformed_into_active_work_frame(self):
        trial = Trial()
        trial.engine = ModeControlEngine(trial.config, trial.planner, trial.robot.fk,
            work_frame={'pose': [0., 0., 0., 0., np.pi / 2, 0.]})
        trial.enter_fine()
        before = trial.robot.read(trial.now).pose
        decision = trial.step(grip=1., left=(0., 1.))
        self.assertTrue(decision.plan.accepted)
        delta = decision.plan.pose.position - before.position
        self.assertLess(delta[0], 0.)
        np.testing.assert_allclose(delta[1:], 0., atol=1e-12)

    def test_active_fine_cannot_switch_and_drop_stop_request_on_grip_release(self):
        trial = Trial().enter_fine()
        trial.step(grip=1., right=(0., 1.), apply=True)
        decision = trial.step(grip=0., y=True)
        self.assertEqual(trial.engine.control_mode, 'fine')
        self.assertTrue(decision.request_stop)

    def test_y_requires_real_release_and_neutral_before_first_toggle(self):
        trial = Trial()
        trial.step(y=True)
        trial.step(y=True)
        self.assertEqual(trial.engine.control_mode, "coarse")
        trial.step(y=False)
        changed = trial.step(y=True)
        self.assertEqual(trial.engine.control_mode, "fine")
        self.assertEqual([e["event"] for e in changed.events].count("control_mode_changed"), 1)

    def test_y_held_does_not_toggle_repeatedly(self):
        trial = Trial()
        trial.arm_coarse_inputs()
        trial.step(y=True)
        for _ in range(5):
            decision = trial.step(y=True)
            self.assertEqual(trial.engine.control_mode, "fine")
            self.assertFalse(any(e["event"] == "control_mode_changed" for e in decision.events))

    def test_y_with_grip_or_either_displaced_stick_is_ignored_and_consumed(self):
        for options in (dict(grip=1.), dict(right=(.7, 0.)), dict(left=(0., -.7))):
            with self.subTest(options=options):
                trial = Trial()
                trial.arm_coarse_inputs()
                ignored = trial.step(y=True, **options)
                self.assertEqual(trial.engine.control_mode, "coarse")
                self.assertTrue(any(e["event"] == "control_mode_switch_ignored" for e in ignored.events))
                trial.step(y=True)
                self.assertEqual(trial.engine.control_mode, "coarse")
                trial.step(y=False)
                trial.step(y=True)
                self.assertEqual(trial.engine.control_mode, "fine")

    def test_stop_gate_prevents_mode_switch(self):
        trial = Trial()
        trial.arm_coarse_inputs()
        trial.engine.set_stop_blocked(True)
        decision = trial.step(y=True)
        self.assertEqual(trial.engine.control_mode, "coarse")
        self.assertIsNone(decision.plan)

    def test_returning_to_coarse_invalidates_old_alignment(self):
        trial = Trial().enter_fine()
        trial.step(grip=0., y=False)
        switched = trial.step(grip=0., y=True)
        self.assertEqual(trial.engine.control_mode, "coarse")
        self.assertEqual(switched.state, "WAIT_ALIGNMENT")
        self.assertFalse(trial.engine.mapper.calibrated)
        decision = trial.step(grip=1., y=False)
        self.assertIsNone(decision.plan)
        self.assertEqual(decision.status, "release_grip_then_press_trigger")

    def test_fine_mode_ignores_large_hand_translation_and_rotation_changes(self):
        trial = Trial().enter_fine()
        first = trial.step(grip=1., right=(0., 1.), apply=True)
        self.assertTrue(first.plan.accepted)
        second = trial.step(grip=1., right=(0., 1.),
            pose=[100., -50., 80., 1., 0., 0., 0.], apply=True)
        self.assertTrue(second.plan.accepted)
        self.assertEqual(second.state, "ACTIVE")
        self.assertFalse(any(e.get("event") == "tracking_invalidated" for e in second.events))
        delta = second.plan.pose.position-first.plan.pose.position
        np.testing.assert_allclose(delta, [0., 0., .0001], atol=1e-12)

    def test_right_diagonal_uses_maximum_component_and_can_change_winner(self):
        trial = Trial().enter_fine()
        roll = trial.step(grip=1., right=(-.9, .6), apply=True)
        self.assertTrue(roll.plan.accepted)
        self.assertEqual(tuple(x.axis for x in trial.engine.fine_intents), ("right_x",))
        np.testing.assert_allclose(roll.plan.joint_deg[:5], 0., atol=1e-12)
        self.assertGreater(roll.plan.joint_deg[5], 0.)
        linear = trial.step(grip=1., right=(-.6, .9), apply=True)
        self.assertTrue(linear.plan.accepted)
        self.assertEqual(tuple(x.axis for x in trial.engine.fine_intents), ("right_y",))
        self.assertGreater(linear.plan.pose.position[2], roll.plan.pose.position[2])

    def test_left_diagonal_uses_maximum_component_and_left_is_tool_positive_y(self):
        trial = Trial(joints=[0., 0., 0., 60., 0., 0.]).enter_fine()
        measured = trial.robot.read(trial.now).pose
        decision = trial.step(grip=1., left=(-1., .6))
        self.assertTrue(decision.plan.accepted)
        self.assertEqual(tuple(x.axis for x in trial.engine.fine_intents), ("left_x",))
        np.testing.assert_allclose(decision.plan.pose.position-measured.position,
            quat_to_matrix(measured.quaternion)[:, 1]*.0001, atol=1e-12)

    def test_left_up_is_world_z_even_when_tool_is_tilted(self):
        trial = Trial(joints=[0., 0., 0., 60., 0., 0.]).enter_fine()
        measured = trial.robot.read(trial.now).pose
        decision = trial.step(grip=1., left=(.6, 1.))
        self.assertTrue(decision.plan.accepted)
        self.assertEqual(tuple(x.axis for x in trial.engine.fine_intents), ("left_y",))
        np.testing.assert_allclose(decision.plan.pose.position-measured.position,
            [0., 0., .0001], atol=1e-12)

    def test_right_up_uses_current_tool_z_when_tool_is_tilted(self):
        trial = Trial(joints=[0., 0., 0., 60., 0., 0.]).enter_fine()
        measured = trial.robot.read(trial.now).pose
        decision = trial.step(grip=1., right=(.6, 1.))
        self.assertTrue(decision.plan.accepted)
        np.testing.assert_allclose(decision.plan.pose.position-measured.position,
            quat_to_matrix(measured.quaternion)[:, 2]*.0001, atol=1e-12)

    def test_pure_right_x_changes_only_j6_and_does_not_use_ik(self):
        for x, sign in ((-1., 1.), (1., -1.)):
            with self.subTest(x=x):
                trial = Trial().enter_fine()
                decision = trial.step(grip=1., right=(x, 0.))
                self.assertTrue(decision.plan.accepted)
                np.testing.assert_allclose(decision.plan.joint_deg[:5], trial.robot.joint_deg[:5])
                self.assertAlmostEqual(decision.plan.joint_deg[5], sign*.06)
                self.assertEqual(trial.ik_calls, [])

    def test_both_sticks_produce_one_combined_translation_plan(self):
        trial = Trial().enter_fine()
        measured = trial.robot.read(trial.now).pose
        decision = trial.step(grip=1., right=(.6, 1.), left=(-1., .6))
        self.assertTrue(decision.plan.accepted)
        self.assertEqual(tuple(x.axis for x in trial.engine.fine_intents), ("right_y", "left_x"))
        self.assertEqual(len(trial.ik_calls), 1)
        delta = decision.plan.pose.position-measured.position
        self.assertAlmostEqual(np.linalg.norm(delta), .0001)
        np.testing.assert_allclose(delta/np.linalg.norm(delta), [0., 2**-.5, 2**-.5])

    def test_rotation_plus_left_translation_is_one_coherent_ik_plan(self):
        trial = Trial().enter_fine()
        measured = trial.robot.read(trial.now).pose
        decision = trial.step(grip=1., right=(1., .6), left=(.6, 1.))
        self.assertTrue(decision.plan.accepted)
        self.assertEqual(tuple(x.axis for x in trial.engine.fine_intents), ("right_x", "left_y"))
        self.assertEqual(len(trial.ik_calls), 1)
        np.testing.assert_allclose(decision.plan.pose.position-measured.position, [0., 0., .0001])
        self.assertAlmostEqual(decision.plan.joint_deg[5], -.06)

    def test_centering_requests_one_stop_and_clears_fine_intents(self):
        trial = Trial().enter_fine()
        trial.step(grip=1., right=(0., 1.), apply=True)
        stop = trial.step(grip=1.)
        self.assertTrue(stop.request_stop)
        self.assertIsNone(stop.plan)
        self.assertEqual(stop.status, "fine_stick_neutral")
        self.assertEqual(trial.engine.fine_intents, ())
        repeated = trial.step(grip=1.)
        self.assertFalse(repeated.request_stop)
        self.assertIsNone(repeated.plan)

    def test_stop_blocked_suppresses_stick_plans(self):
        trial = Trial().enter_fine()
        trial.step(grip=1., right=(0., 1.), apply=True)
        trial.engine.set_stop_blocked(True)
        for _ in range(4):
            decision = trial.step(grip=1., right=(1., 0.), left=(0., 1.))
            self.assertIsNone(decision.plan)
            self.assertEqual(decision.status, "awaiting_stop_confirmation")
            self.assertEqual(trial.engine.fine_intents, ())

    def test_grip_release_stops_once_and_reengagement_requires_centered_sticks(self):
        trial = Trial().enter_fine()
        trial.step(grip=1., right=(0., 1.), apply=True)
        stop = trial.step(grip=0., right=(0., 1.))
        self.assertTrue(stop.request_stop)
        self.assertIsNone(stop.plan)
        self.assertFalse(trial.step(grip=0., right=(0., 1.)).request_stop)
        blocked = trial.step(grip=1., right=(0., 1.))
        self.assertIsNone(blocked.plan)
        self.assertEqual(blocked.status, "fine_center_sticks")
        trial.step(grip=1.)
        resumed = trial.step(grip=1., right=(0., 1.))
        self.assertTrue(resumed.plan.accepted)

    def test_invalid_or_old_motion_samples_stop_active_fine_motion(self):
        for options in (dict(valid=False), dict(right=(float("nan"), 0.)),
                        dict(left=(1.01, 0.)), dict(age_ns=201_000_000)):
            with self.subTest(options=options):
                trial = Trial().enter_fine()
                trial.step(grip=1., right=(0., 1.), apply=True)
                bad = trial.step(grip=1., **options)
                self.assertTrue(bad.request_stop)
                self.assertIsNone(bad.plan)
                self.assertEqual(bad.status, "fine_input_unavailable")
                self.assertFalse(trial.engine.inputs_armed)

    def test_nonprogressing_motion_timestamp_cannot_keep_commands_alive(self):
        trial = Trial().enter_fine()
        trial.step(grip=1., right=(0., 1.), apply=True)
        frozen = trial.last_motion["timestamp_ns"]
        for _ in range(9):
            decision = trial.step(grip=1., right=(0., 1.), motion_stamp=frozen)
            self.assertIsNone(decision.plan)
        expired = trial.step(grip=1., right=(0., 1.), motion_stamp=frozen, elapsed_ns=30_000_000)
        self.assertTrue(expired.request_stop)
        self.assertEqual(expired.status, "fine_input_unavailable")

    def test_axis_timestamp_resuming_after_gap_still_stops_and_disarms(self):
        trial = Trial().enter_fine()
        trial.step(grip=1., right=(0., 1.), apply=True)
        frozen = trial.last_motion["timestamp_ns"]
        for _ in range(9):
            trial.step(grip=1., right=(0., 1.), motion_stamp=frozen)
        # The axis cache resumes on the same tick that it crosses its timeout;
        # the right-hand frame itself has continued to progress normally.
        expired = trial.step(grip=1., right=(0., 1.), elapsed_ns=40_000_000)
        self.assertTrue(expired.request_stop)
        self.assertIsNone(expired.plan)
        self.assertFalse(trial.engine.inputs_armed)
        held = trial.step(grip=1., right=(0., 1.))
        self.assertIsNone(held.plan)
        self.assertFalse(trial.engine.inputs_armed)
        trial.step(grip=0.)
        self.assertTrue(trial.engine.inputs_armed)
        trial.step(grip=1.)
        resumed = trial.step(grip=1., right=(0., 1.))
        self.assertTrue(resumed.plan.accepted)

    def test_stop_blocked_release_cannot_reengage_with_displaced_sticks(self):
        trial = Trial().enter_fine()
        trial.step(grip=1., right=(0., 1.), apply=True)
        # Runtime sends the early Grip stop before its robot feedback read,
        # so the engine sees blocked=True on the release sample itself.
        trial.engine.set_stop_blocked(True)
        trial.step(grip=0., right=(0., 1.))
        self.assertTrue(trial.engine._wait_neutral)
        trial.engine.set_stop_blocked(False)
        for _ in range(2):
            held = trial.step(grip=1., right=(0., 1.))
            self.assertIsNone(held.plan)
            self.assertEqual(held.status, "fine_center_sticks")
        trial.step(grip=1.)
        resumed = trial.step(grip=1., right=(0., 1.))
        self.assertTrue(resumed.plan.accepted)

    def test_mode_toggle_consumes_trigger_held_edge_and_rearms_alignment_release(self):
        trial = Trial().enter_fine()
        trial.step(grip=0., trigger=1., y=False)
        ignored = trial.step(grip=0., trigger=1., y=True)
        self.assertEqual(trial.engine.control_mode, "fine")
        self.assertTrue(any(e["event"] == "control_mode_switch_ignored" for e in ignored.events))
        trial.step(grip=0., trigger=0., y=True)
        self.assertEqual(trial.engine.control_mode, "fine")
        trial.step(grip=0., trigger=0., y=False)
        switched = trial.step(grip=0., trigger=0., y=True)
        self.assertEqual(trial.engine.control_mode, "coarse")
        self.assertFalse(trial.engine.mapper.calibrated)
        self.assertTrue(trial.engine.trigger_down)
        held = trial.step(grip=0., trigger=1., y=True)
        self.assertFalse(trial.engine.mapper.calibrated)
        self.assertFalse(any(e["event"] == "alignment" for e in held.events))
        trial.step(grip=0., trigger=0., y=False)
        aligned = trial.step(grip=0., trigger=1., y=False)
        self.assertTrue(trial.engine.mapper.calibrated)
        self.assertEqual(aligned.status, "aligned_release_trigger_then_grip")

    def test_stalled_pose_timestamp_cannot_be_hidden_by_fresh_stick_timestamps(self):
        trial = Trial().enter_fine()
        trial.step(grip=1., right=(0., 1.), apply=True)
        frozen = trial.last_frame.timestamp_ns
        for _ in range(9):
            decision = trial.step(grip=1., right=(0., 1.), frame_stamp=frozen)
            self.assertIsNone(decision.plan)
        expired = trial.step(grip=1., right=(0., 1.), frame_stamp=frozen, elapsed_ns=30_000_000)
        self.assertTrue(expired.request_stop)
        self.assertIsNone(expired.plan)
        self.assertEqual(expired.status, "xr_timestamp_timeout")

    def test_axis_epoch_reset_requires_release_and_center_before_resuming(self):
        trial = Trial().enter_fine()
        trial.step(grip=1., right=(0., 1.), apply=True)
        reset = trial.step(grip=1., right=(0., 1.), motion_stamp=1)
        self.assertTrue(reset.request_stop)
        self.assertIsNone(reset.plan)
        held = trial.step(grip=1., right=(0., 1.), motion_stamp=2)
        self.assertIsNone(held.plan)
        self.assertFalse(trial.engine.inputs_armed)
        trial.step(grip=0., motion_stamp=3)
        self.assertTrue(trial.engine.inputs_armed)
        centered = trial.step(grip=1., motion_stamp=4)
        self.assertIsNone(centered.plan)
        resumed = trial.step(grip=1., right=(0., 1.), motion_stamp=5)
        self.assertTrue(resumed.plan.accepted)

    def test_optional_motion_input_failure_does_not_destroy_coarse_input_path(self):
        trial = Trial()
        trial.arm_coarse_inputs()
        aligned = trial.step(trigger=1., valid=False)
        self.assertEqual(aligned.status, "aligned_release_trigger_then_grip")
        trial.step(grip=1., trigger=0., valid=False)
        moved = trial.step(grip=1., valid=False, pose=[.2001, .5, -.3, 0., 0., 0., 1.])
        self.assertIsNotNone(moved.plan)
        self.assertTrue(moved.plan.accepted)

    def test_a_b_remain_independent_gripper_requests_in_fine_mode(self):
        trial = Trial().enter_fine()
        close = trial.step(grip=0., b=True)
        self.assertEqual(close.gripper_position, 1)
        trial.step(grip=0., b=False)
        opened = trial.step(grip=0., a=True, elapsed_ns=120_000_000)
        self.assertEqual(opened.gripper_position, 1000)
        self.assertIsNone(opened.plan)
        self.assertEqual(trial.engine.control_mode, "fine")


if __name__ == "__main__":
    unittest.main()
