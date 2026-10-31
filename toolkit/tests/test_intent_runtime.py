"""Bounded operator intent stays visible separately from sent commands."""
import json
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest

import numpy as np

from teleop_toolkit.config import load_config, validate_config
from teleop_toolkit.control import ControlEngine
from teleop_toolkit.math3d import matrix_to_quat
from teleop_toolkit.planner import ReachabilityPlanner
from teleop_toolkit.recording import SessionRecorder
from teleop_toolkit.runtime import dispatch, record_tick
from teleop_toolkit.simulation import SimulatedRobot


class IntentRuntimeTests(unittest.TestCase):
    def test_large_hand_target_keeps_running_and_records_raw_bounded_and_sent_poses(self):
        config = load_config()
        config['control'].update(scale_factor=.8)
        config['safety'].update(intent_policy='bounded', max_linear_speed_m_s=.02,
                                max_joint_velocity_deg_s=8, max_joint_step_deg=.16,
                                workspace={axis: {'min': -1, 'max': 1} for axis in 'xyz'})
        robot = SimulatedRobot()
        planner = ReachabilityPlanner(robot.solve_ik, robot.lower_deg, robot.upper_deg,
                                      dict(config['safety'], control_rate_hz=50))
        engine = ControlEngine(config, planner)
        q = matrix_to_quat(np.asarray(config['alignment']['tool_axes_in_controller']).T)
        counts = dict(arm_tx=0, gripper_tx=0, stop_tx=0)
        with tempfile.TemporaryDirectory() as directory:
            recorder = SessionRecorder(directory, {'simulation': True})
            for index in range(55):
                now = 1_000_000_000 + index * 20_000_000
                frame = SimpleNamespace(timestamp_ns=now,
                    right_pose=np.r_[[.2 + (.11 if index >= 5 else 0), .5, -.3], q[1:], q[0]],
                    right_grip=float(index >= 4), right_trigger=float(index == 2),
                    right_a=False, right_b=False)
                snapshot = robot.read(now)
                decision = engine.tick(frame, snapshot, now)
                dispatch(decision, robot, 'joint', True, counts)
                record_tick(recorder, decision, snapshot, frame, engine, counts,
                            now_ns=now, mode='simulation', simulation=True)
                if index >= 5:
                    self.assertEqual(decision.state, 'ACTIVE')
                    self.assertTrue(decision.plan.accepted)
            recorder.close(result='completed', **counts)
            rows = [json.loads(line) for line in (recorder.path / 'states.jsonl').read_text().splitlines()]
        first = rows[5]
        self.assertAlmostEqual(first['requested_pose']['position_m'][0], .438)
        self.assertAlmostEqual(first['bounded_requested_pose']['position_m'][0], .4)
        self.assertLessEqual(first['command_pose']['position_m'][0], .350400001)
        self.assertIn('position_lead', first['intent_limits'])
        self.assertGreater(counts['arm_tx'], 45)
        self.assertEqual(counts['stop_tx'], 0)
        self.assertLessEqual(robot.fk(robot.joint_deg).position[0], .370000001)

    def test_unknown_intent_policy_cannot_silently_change_safety_behavior(self):
        for value in ('ignore_limits', None, True, []):
            with self.subTest(value=value):
                config = load_config()
                config['safety']['intent_policy'] = value
                with self.assertRaisesRegex(ValueError, 'intent_policy'):
                    validate_config(config)

    def test_command_margin_must_be_finite_and_nonnegative(self):
        for value in (-.001, float('nan'), float('inf'), True, '.002', None):
            with self.subTest(value=value):
                config = load_config()
                config['safety']['command_workspace_margin_m'] = value
                with self.assertRaisesRegex(ValueError, 'command_workspace_margin_m'):
                    validate_config(config)

    def test_command_margin_cannot_consume_a_workspace_axis(self):
        config = load_config()
        config['safety']['workspace'] = {axis: {'min': -.05, 'max': .05} for axis in 'xyz'}
        config['safety']['command_workspace_margin_m'] = .002
        validate_config(config)
        for value in (.05, .06):
            with self.subTest(value=value):
                config['safety']['command_workspace_margin_m'] = value
                with self.assertRaisesRegex(ValueError, 'command_workspace_margin_m'):
                    validate_config(config)


if __name__ == '__main__':
    unittest.main()
