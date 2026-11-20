"""Warm streams discard every image until a distinct manual start command."""
import json
from pathlib import Path
import tempfile
import time
import unittest

from teleop_toolkit.episode_recording import EpisodeRecorder
from test_episode_recording import FakeCapture


class TraceCapture(FakeCapture):
    def start(self):
        with Path(self.config['trace']).open('a') as stream:
            stream.write(json.dumps(dict(event='start',mode=self.mode))+'\n')
        return super().start()
    def close(self):
        with Path(self.config['trace']).open('a') as stream:
            stream.write(json.dumps(dict(event='close'))+'\n')
        super().close()


class CameraPrewarmTests(unittest.TestCase):
    def setUp(self):
        self.temp=tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.root=Path(self.temp.name)
        self.trace=self.root/'camera.jsonl'

    def recorder(self, **options):
        camera=dict(trace=str(self.trace))
        camera.update(options.pop('camera',{}))
        config=dict(prewarm=True,prewarm_s=.1,mode='rgb',camera=camera)
        config.update(options)
        recorder=EpisodeRecorder(config,self.root/'episodes',{},camera_factory=TraceCapture)
        self.addCleanup(recorder.close)
        return recorder

    def wait(self,recorder,predicate,*,feed=False,timeout=4):
        deadline=time.monotonic()+timeout
        while time.monotonic()<deadline:
            if feed:
                now=time.monotonic_ns()
                recorder.observe(dict(state_timestamp_ns=now,joint_deg=[.1]*6))
            status=recorder.status
            if predicate(status):return status
            time.sleep(.005)
        self.fail(str(recorder.status))

    def test_prewarm_and_idle_keep_streaming_without_any_episode_or_image_files(self):
        recorder=self.recorder()
        recorder.prewarm_camera()
        self.assertFalse(recorder.request_start())
        status=self.wait(recorder,lambda s:s['camera_state']=='READY')
        self.assertEqual(status['state'],'IDLE')
        self.assertIsNone(status['path'])
        time.sleep(.15)
        self.assertFalse((self.root/'episodes').exists())
        events=[json.loads(x) for x in self.trace.read_text().splitlines()]
        self.assertEqual(events,[dict(event='start',mode='rgbd')])
        recorder.close()
        events=[json.loads(x) for x in self.trace.read_text().splitlines()]
        self.assertEqual(events[-1],dict(event='close'))

    def test_manual_start_reuses_prewarmed_camera_and_saves_only_selected_rgb(self):
        recorder=self.recorder()
        recorder.prewarm_camera()
        self.wait(recorder,lambda s:s['camera_state']=='READY')
        self.assertTrue(recorder.request_start())
        self.wait(recorder,lambda s:s['state']=='RECORDING')
        self.wait(recorder,lambda s:s['counts'].get('rgb',0)>=5,feed=True)
        recorder.request_stop()
        status=self.wait(recorder,lambda s:s['state']=='IDLE')
        episode=Path(status['path'])
        meta=json.loads((episode/'episode.json').read_text())
        self.assertTrue(meta['camera_prewarmed'])
        self.assertEqual(meta['capture_mode'],'rgbd')
        self.assertEqual(meta['mode'],'rgb')
        self.assertFalse((episode/'depth').exists())
        frames=[json.loads(x) for x in (episode/'frames.jsonl').read_text().splitlines()]
        self.assertTrue(frames)
        self.assertTrue(all(x['timestamp_ns']>=meta['actual_start_ns'] for x in frames))
        events=[json.loads(x) for x in self.trace.read_text().splitlines()]
        self.assertEqual(sum(e['event']=='start' for e in events),1)

    def test_prewarm_requires_every_stream_and_failure_never_creates_an_episode(self):
        recorder=self.recorder(startup_timeout_s=.3,camera=dict(only_stream='rgb'))
        recorder.prewarm_camera()
        status=self.wait(recorder,lambda s:s['camera_state']=='ERROR')
        self.assertIn('warmup timed out',status['error'])
        self.assertFalse((self.root/'episodes').exists())
        self.assertFalse(recorder.request_start())

    def test_press_held_during_warmup_does_not_start_when_ready(self):
        recorder=self.recorder(prewarm_s=.3)
        recorder.prewarm_camera()
        def left(stamp, trigger=0.):
            now=time.monotonic_ns()
            recorder.observe_controls(dict(valid=True,timestamp_ns=stamp,pc_read_ns=now,
                stream_timestamp_ns=stamp,stream_pc_read_ns=now,grip=0.,trigger=trigger,x=False,y=False))
        for stamp in (1000,2000,3000):left(stamp)
        left(4000,1.)
        self.wait(recorder,lambda s:s['camera_state']=='READY')
        left(5000,1.)
        self.assertEqual(recorder.status['state'],'IDLE')
        self.assertIsNone(recorder.status['path'])
        # Warmup may exceed the normal XR timeout: release and confirm the
        # connection with fresh samples, then make a new physical press.
        for stamp in (6000,7000,8000):left(stamp)
        left(9000,1.)
        self.assertEqual(recorder.status['state'],'STARTING')

    def test_close_interrupts_warmup_without_creating_recording(self):
        recorder=self.recorder(prewarm_s=2.)
        recorder.prewarm_camera()
        self.wait(recorder,lambda s:self.trace.exists())
        status=recorder.close()
        self.assertEqual(status['state'],'CLOSED')
        self.assertFalse(recorder.process.is_alive())
        self.assertFalse((self.root/'episodes').exists())


if __name__=='__main__':unittest.main()
