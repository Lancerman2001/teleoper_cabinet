"""Initial MoveJ/prewarm admission with fake feedback and virtual time."""
from copy import deepcopy
import io
import json
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import MagicMock, patch

import numpy as np

from published_profile import simulated_full_profile
from teleop_toolkit import hardware
from teleop_toolkit.config import validate_config
from teleop_toolkit.runtime import run_live
from teleop_toolkit.startup_preparation import prepare_initial_position
from test_full_function_limits import FullLoopRobot, VirtualClock


TARGET = np.array([99., 8., -153., 3., 58., 0.])


class WarmCamera:
    def __init__(self, clock, *, ready_s=.8, fail=False):
        self.clock, self.ready_s, self.fail = clock, ready_s, fail
        self.started = None
    def prewarm_camera(self):self.started = self.clock.monotonic()
    @property
    def status(self):
        if self.fail:return dict(camera_state='ERROR', error='synthetic warmup failure')
        return dict(camera_state='READY' if self.clock.monotonic()-self.started >= self.ready_s else 'WARMING')
    def request_start(self, *args, **kwargs):raise AssertionError('Initialization must not record')


class PreparingRobot:
    def __init__(self, clock, *, stuck=False, planning_until=.3, stale=False, slow_query=False):
        self.clock, self.stuck, self.planning_until, self.stale = clock, stuck, planning_until, stale
        self.slow_query=slow_query
        self.calls = []
    def move_initial_joints(self, joints, **kwargs):
        self.started = self.clock.monotonic()
        self.target = np.asarray(joints).copy()
        self.calls.append((joints.tolist(), kwargs))
    def read(self):
        t = self.clock.monotonic()-self.started
        ratio = 0. if self.stuck else min(1., t/.3)
        return SimpleNamespace(joint_deg=self.target*ratio,
                               read_finished_ns=self.clock.monotonic_ns()-(1_000_000_000 if self.stale else 0))
    def trajectory_idle(self):
        if self.slow_query:self.clock.sleep(.2)
        return self.clock.monotonic()-self.started >= self.planning_until


class StartupPreparationTests(unittest.TestCase):
    def exercise(self, *, timeout=2., ready=.8, fail=False, **robot_options):
        clock = VirtualClock()
        robot = PreparingRobot(clock, **robot_options)
        camera = WarmCamera(clock, ready_s=ready, fail=fail)
        events=[]
        recorder=SimpleNamespace(episodes=camera, metadata={}, event=lambda event:events.append(deepcopy(event)))
        config=simulated_full_profile(initialization=True)
        config['control']['initial_position']['timeout_s']=timeout
        counts=dict(arm_tx=0)
        with patch('teleop_toolkit.startup_preparation.time.monotonic',side_effect=clock.monotonic), \
             patch('teleop_toolkit.startup_preparation.time.monotonic_ns',side_effect=clock.monotonic_ns), \
             patch('teleop_toolkit.startup_preparation.time.sleep',side_effect=clock.sleep), \
             patch('sys.stdout',new_callable=io.StringIO):
            result=prepare_initial_position(robot,recorder,counts,config)
        return result,robot,camera,counts,events

    def test_movej_and_prewarm_finish_before_manual_recording_is_admitted(self):
        result,robot,camera,counts,events=self.exercise()
        self.assertEqual(robot.calls,[(TARGET.tolist(),dict(speed_percent=5,margin_deg=10))])
        self.assertLessEqual(camera.started,robot.started)
        self.assertGreaterEqual(result['elapsed_s'],.8)
        self.assertFalse(result['recording_started'])
        self.assertEqual(result['joint_deg'],TARGET.tolist())
        self.assertEqual(counts['initial_movej_tx'],1)
        self.assertEqual(events[-1]['event'],'startup_preparation_completed')

    def test_near_target_still_waits_for_controller_trajectory_to_end(self):
        result,*_=self.exercise(planning_until=1.2)
        self.assertGreaterEqual(result['elapsed_s'],1.4-1e-8)

    def test_stable_wrong_position_cannot_count_as_arrival(self):
        with self.assertRaisesRegex(TimeoutError,'初始化超时'):
            self.exercise(timeout=.5,stuck=True,planning_until=0,ready=.1)

    def test_camera_failure_stale_feedback_and_slow_camera_do_not_admit_teleoperation(self):
        with self.assertRaisesRegex(RuntimeError,'相机预热失败'):self.exercise(fail=True)
        with self.assertRaisesRegex(RuntimeError,'过期'):self.exercise(stale=True)
        with self.assertRaisesRegex(RuntimeError,'查询期间过期'):self.exercise(slow_query=True)
        with self.assertRaises(TimeoutError):self.exercise(timeout=.5,ready=3.)

    def test_invalid_configuration_does_not_enable_initial_motion(self):
        for field,value in [('joint_deg',[1,2,3]),('joint_deg',[99,8,float('nan'),3,58,0]),
                            ('speed_percent',11),('speed_percent',True),('tolerance_deg',2.)]:
            config=simulated_full_profile(initialization=True)
            config['control']['initial_position'][field]=value
            with self.subTest(field=field,value=value),self.assertRaises(ValueError):validate_config(config)

    def runtime(self, *, interrupt=False, enable_motion=True, initial_enabled=True, expert_data=False):
        config=simulated_full_profile(initialization=True)
        config['recording']['episodes']['states_only_while_recording']=expert_data
        config['control']['initial_position']['enabled']=initial_enabled
        clock=VirtualClock()
        class Robot(FullLoopRobot):
            def move_initial_joints(self,joints,**kwargs):
                self.initial_calls.append(np.array(joints).copy())
                self.joint_deg=np.array(joints).copy()
                if interrupt:raise KeyboardInterrupt()
            def trajectory_idle(self):return True
        robot=Robot(clock,config['robot']);robot.initial_calls=[]
        robot.stop_confirmation_timeout_s=2.5
        source=MagicMock()
        source.read.return_value=hardware.XRFrame(1,np.array([.2,.5,-.3,0,0,0,1.]),0.,0.)
        source.refresh.side_effect=lambda frame,**kwargs:frame
        source.read_motion_controls.return_value=dict(valid=False)
        source.read_left_controls.return_value=dict(valid=False)
        worker=MagicMock()
        worker.start.return_value=dict(bootstrap_phase='READY',tool_voltage_type=2,
            state=dict(enable_state=1,status=1,error=0,mode=1,actpos=1000,current_force=24,temperature=30))
        worker.poll.return_value=worker.close.return_value=[]
        episodes=MagicMock()
        episodes.status=dict(state='IDLE',mode='rgb',camera_state='READY',session_stop_requested=False)
        with tempfile.TemporaryDirectory() as temporary:
            config['recording']['root']=temporary
            config['_config_path']=str(Path(temporary)/'trial.yaml')
            with patch.object(hardware,'RealManBackend',return_value=robot), \
                 patch.object(hardware,'XrSource',return_value=source), \
                 patch('teleop_toolkit.runtime.GripperWorker',return_value=worker), \
                 patch('teleop_toolkit.episode_recording.EpisodeRecorder',return_value=episodes), \
                 patch('builtins.input',return_value='OK'),patch('sys.stdout',new_callable=io.StringIO), \
                 patch('teleop_toolkit.runtime.time.monotonic',side_effect=clock.monotonic), \
                 patch('teleop_toolkit.runtime.time.monotonic_ns',side_effect=clock.monotonic_ns), \
                 patch('teleop_toolkit.runtime.time.sleep',side_effect=clock.sleep):
                result=run_live(config,enable_motion=enable_motion,seconds=.06)
            path,=(Path(temporary)/'default').glob('session-*')
            meta=json.loads((path/'session.json').read_text())
        return result,robot,episodes,meta

    def test_live_entry_reaches_initial_pose_without_canfd_or_automatic_recording(self):
        result,robot,episodes,meta=self.runtime()
        self.assertEqual(result['initial_movej_tx'],1)
        self.assertEqual(len(robot.initial_calls),1)
        self.assertEqual(robot.initial_calls[0].tolist(),TARGET.tolist())
        self.assertEqual(robot.sent_times,[])
        episodes.prewarm_camera.assert_called_once()
        episodes.request_start.assert_not_called()
        self.assertFalse(meta['startup_preparation']['recording_started'])

    def test_initial_move_and_idle_do_not_save_expert_states_before_trigger(self):
        result,robot,episodes,meta=self.runtime(expert_data=True)
        self.assertEqual(result['initial_movej_tx'],1)
        self.assertEqual(meta['rows'],0)
        self.assertGreater(meta['state_recording_window']['discarded_rows'],0)
        episodes.observe.assert_not_called()
        self.assertGreater(episodes.observe_controls.call_count,0)

    def test_ctrl_c_during_initial_movej_requests_stop_and_cleans_up(self):
        result,robot,episodes,meta=self.runtime(interrupt=True)
        self.assertEqual(result['result'],'operator_stop')
        self.assertEqual(result['initial_movej_attempts'],1)
        self.assertGreaterEqual(result['stop_tx'],1)
        self.assertEqual(robot.sent_times,[])
        self.assertTrue(robot.closed)
        episodes.request_start.assert_not_called()

    def test_disabling_initial_move_keeps_camera_prewarm_and_manual_recording_available(self):
        result,robot,episodes,meta=self.runtime(initial_enabled=False)
        self.assertEqual(robot.initial_calls,[])
        episodes.prewarm_camera.assert_called_once()
        self.assertTrue(meta['camera_preparation']['camera_prewarmed'])
        self.assertFalse(meta['camera_preparation']['recording_started'])
        episodes.request_start.assert_not_called()

    def test_read_only_run_can_prewarm_but_never_moves_initial_joints(self):
        result,robot,episodes,meta=self.runtime(enable_motion=False)
        self.assertEqual(robot.initial_calls,[])
        self.assertEqual(result['arm_tx']+result['gripper_tx']+result['stop_tx'],0)
        episodes.prewarm_camera.assert_called_once()
        episodes.request_start.assert_not_called()


if __name__=='__main__':unittest.main()
