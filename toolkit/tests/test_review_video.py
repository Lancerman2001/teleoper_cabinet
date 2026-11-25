"""OpenCV export preserves frame order and pairs telemetry by image time."""
import json
from pathlib import Path
import tempfile
import unittest

import cv2
import numpy as np

from teleop_toolkit.review_video import make_review_video, frame_values
from teleop_toolkit.gripper_opening import opening_percent
from teleop_toolkit.time_alignment import StateHistory


class ReviewVideoTests(unittest.TestCase):
    def episode(self, root):
        episode = root/'session/episodes/episode-synthetic'
        (episode/'rgb').mkdir(parents=True)
        (episode/'episode.json').write_text(json.dumps(dict(camera=dict(requested_profile=dict(fps=30)),
            config=dict(control=dict(gripper_close=1, gripper_open=1000)))))
        states, frames = [], []
        for i in range(3):
            stamp = 1_000_000_000+i*33_333_333
            states.append(dict(state_timestamp_ns=stamp, joint_deg=[float(i)]*6,
                robot_read_finished_ns=stamp+100,
                gripper=dict(actpos=[1, 500, 1000][i], sample_timestamp_ns=stamp-1000,
                             sampled_at_monotonic_ns=stamp)))
            name=f'rgb/{i:08d}.jpg'
            self.assertTrue(cv2.imwrite(str(episode/name), np.full((240, 320, 3), 80+i*30, np.uint8)))
            frames.append(dict(frame_index=i, frame_number=i+4, timestamp_ns=stamp,
                pc_received_ns=stamp+1_000_000, stream='rgb', file=name,
                pairing=dict(status='interpolated_PC_timestamp_estimate', joint_deg_estimate=[float(i)]*6)))
        (episode/'states.jsonl').write_text(''.join(json.dumps(row)+'\n' for row in states))
        # A shuffled index verifies that matching does not use list positions.
        (episode/'frames.jsonl').write_text(''.join(json.dumps(frames[i])+'\n' for i in (2, 0, 1)))
        return episode, frames

    def test_video_decodes_all_frames_in_order_with_independent_joint_and_jaw_updates(self):
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            episode, _ = self.episode(root)
            original = {p.name:p.read_bytes() for p in (episode/'rgb').glob('*.jpg')}
            report = make_review_video(episode)
            self.assertEqual(report['decoded_frames'], 3)
            self.assertEqual(report['missing_joint_frames'], 0)
            self.assertEqual(report['missing_gripper_frames'], 0)
            rows = [json.loads(line) for line in Path(report['per_frame_index']).read_text().splitlines()]
            self.assertEqual([r['source_frame_index'] for r in rows], [0, 1, 2])
            self.assertEqual([r['joint_deg'][0] for r in rows], [0., 1., 2.])
            self.assertEqual([r['gripper']['position'] for r in rows], [1, 500, 1000])
            self.assertEqual(original, {p.name:p.read_bytes() for p in (episode/'rgb').glob('*.jpg')})

    def test_stale_gripper_is_missing_instead_of_replaying_old_feedback(self):
        with tempfile.TemporaryDirectory() as temporary:
            episode, frames = self.episode(Path(temporary))
            history = StateHistory(episode/'states.jsonl', 100_000_000)
            frame = dict(frames[-1], timestamp_ns=2_000_000_000, pc_received_ns=2_001_000_000)
            self.assertIsNone(frame_values(frame, history)['gripper'])

    def test_closed_mode_normalizes_old_feedback_and_402_remains_in_range(self):
        with tempfile.TemporaryDirectory() as temporary:
            episode, frames = self.episode(Path(temporary))
            state_path = episode/'states.jsonl'
            states = [json.loads(line) for line in state_path.read_text().splitlines()]
            states[0]['gripper'].update(mode=2, actpos=-4)
            states[1]['gripper'].update(mode=1, actpos=402)
            state_path.write_text(''.join(json.dumps(row)+'\n' for row in states))
            history = StateHistory(state_path, 100_000_000)
            closed = frame_values(frames[0], history)['gripper']
            opened = frame_values(frames[1], history)['gripper']
            self.assertEqual((closed['position'], closed['actpos'], opening_percent(closed['position'])),
                             (1, -4, 0.))
            self.assertEqual(closed['closed_zero_offset'], -5)
            self.assertEqual((opened['position'], opened['actpos']), (402, 402))
            self.assertIsNone(opened['closed_zero_offset'])
            self.assertAlmostEqual(opening_percent(opened['position']), 40.14014, places=5)

    def test_missing_image_cannot_leave_a_complete_video_or_index(self):
        with tempfile.TemporaryDirectory() as temporary:
            episode, frames = self.episode(Path(temporary))
            (episode/frames[-1]['file']).unlink()
            output = Path(temporary)/'video.mp4'
            with self.assertRaises(OSError):
                make_review_video(episode, output)
            self.assertFalse(output.exists())
            self.assertFalse(output.with_suffix('.frames.jsonl').exists())
            self.assertEqual(list(Path(temporary).glob('.*.mp4')), [])

    def test_existing_output_and_invalid_fps_are_rejected(self):
        with tempfile.TemporaryDirectory() as temporary:
            episode, _ = self.episode(Path(temporary))
            output = Path(temporary)/'keep.mp4'
            output.write_bytes(b'keep existing export')
            with self.assertRaises(FileExistsError):
                make_review_video(episode, output)
            self.assertEqual(output.read_bytes(), b'keep existing export')
            for fps in (0, -1, float('nan'), 121):
                with self.subTest(fps=fps), self.assertRaises(ValueError):
                    make_review_video(episode, Path(temporary)/'unused.mp4', fps=fps)


if __name__ == '__main__':
    unittest.main()
