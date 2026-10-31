"""Pose progress policy validation and backward-compatible tick telemetry."""
from copy import deepcopy
import json
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest

import numpy as np

from teleop_toolkit.config import load_config, validate_config
from teleop_toolkit.control import Decision
from teleop_toolkit.math3d import Pose
from teleop_toolkit.recording import SessionRecorder
from teleop_toolkit.runtime import record_tick


class ProgressConfigRecordingTests(unittest.TestCase):
    def test_missing_policy_retains_legacy_configuration_without_mutation(self):
        config = load_config()
        config['safety'].pop('pose_progress_policy', None)
        before = deepcopy(config)
        self.assertIs(validate_config(config), config)
        self.assertEqual(config, before)
        self.assertNotIn('pose_progress_policy', config['safety'])

    def test_both_explicit_policies_are_valid_without_changing_other_limits(self):
        for policy in ('coupled', 'independent'):
            with self.subTest(policy=policy):
                config = load_config()
                config['safety']['pose_progress_policy'] = policy
                before = deepcopy(config)
                self.assertIs(validate_config(config), config)
                self.assertEqual(config, before)

    def test_unknown_policy_strings_are_rejected(self):
        for value in ('', 'separate', 'Independent', 'coupled '):
            with self.subTest(value=value):
                config = load_config()
                config['safety']['pose_progress_policy'] = value
                with self.assertRaisesRegex(ValueError, 'safety.pose_progress_policy'):
                    validate_config(config)

    def test_nonstring_policies_are_rejected(self):
        for value in (None, True, False, 0, 1, .5, [], {}, ['coupled']):
            with self.subTest(value=value):
                config = load_config()
                config['safety']['pose_progress_policy'] = value
                with self.assertRaisesRegex(ValueError, 'safety.pose_progress_policy'):
                    validate_config(config)

    def recorded_row(self, plan):
        pose = Pose(np.array([.3, .1, .5]), np.array([1., 0, 0, 0]))
        snapshot = SimpleNamespace(read_started_ns=100, read_finished_ns=120,
            joint_deg=np.zeros(6), pose=pose, gripper=None)
        decision = Decision('ACTIVE' if plan is not None else 'READY',
            'backtracked' if plan is not None else 'grip_released',
            requested=pose if plan is not None else None, plan=plan, segment_id=2)
        # A minimal legacy engine intentionally has no planner wrapper.
        engine = SimpleNamespace(mapper=SimpleNamespace(generation=3))
        with tempfile.TemporaryDirectory() as directory:
            recorder = SessionRecorder(directory, {'simulation': True})
            record_tick(recorder, decision, snapshot, None, engine,
                {'arm_tx': 4, 'gripper_tx': 0, 'stop_tx': 0},
                now_ns=130, mode='motion', simulation=True)
            recorder.close(result='completed')
            return json.loads((Path(recorder.path) / 'states.jsonl').read_text())

    @staticmethod
    def legacy_plan():
        return SimpleNamespace(accepted=True, pose=None, joint_deg=np.zeros(6),
            scale=.125, attempts=4)

    def test_recording_saves_independent_progress_and_legacy_step_scale(self):
        plan = self.legacy_plan()
        plan.translation_scale, plan.rotation_scale = .5, .125
        row = self.recorded_row(plan)
        self.assertEqual(row['translation_scale'], .5)
        self.assertEqual(row['rotation_scale'], .125)
        self.assertEqual(row['step_scale'], .125)
        self.assertEqual(row['status'], 'backtracked')
        self.assertEqual(row['arm_tx'], 4)
        self.assertTrue(row['demonstration_valid'])

    def test_legacy_plan_stub_records_null_progress_fields(self):
        row = self.recorded_row(self.legacy_plan())
        self.assertIsNone(row['translation_scale'])
        self.assertIsNone(row['rotation_scale'])
        self.assertEqual(row['step_scale'], .125)

    def test_tick_without_plan_records_null_progress_fields(self):
        row = self.recorded_row(None)
        self.assertIsNone(row['translation_scale'])
        self.assertIsNone(row['rotation_scale'])
        self.assertIsNone(row['step_scale'])
        self.assertFalse(row['demonstration_valid'])


if __name__ == '__main__':
    unittest.main()
