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
                            ('speed_percent',11),('speed_percent',True),('tolerance_deg',2.),
                            ('move_on_startup','false'),('move_on_startup',0)]:
            config=simulated_full_profile(initialization=True)
            config['control']['initial_position'][field]=value
            with self.subTest(field=field,value=value),self.assertRaises(ValueError):validate_config(config)

    def runtime(self, *, interrupt=False, enable_motion=True, initial_enabled=True, expert_data=False,
                return_scenario=None, move_on_startup=None, starting_joints=None):
        config=simulated_full_profile(initialization=True)
        config['recording']['episodes']['states_only_while_recording']=expert_data
        initial = config['control']['initial_position']
        initial['enabled'] = initial_enabled
        if move_on_startup is None:
            initial.pop('move_on_startup', None)
        else:
            initial['move_on_startup'] = move_on_startup
        clock=VirtualClock()
        class Robot(FullLoopRobot):
            def move_initial_joints(self,joints,**kwargs):
                self.initial_calls.append(np.array(joints).copy())
                self.initial_speed_percent = kwargs['speed_percent']
                self.joint_deg=np.array(joints).copy()
                if interrupt:raise KeyboardInterrupt()
            def trajectory_idle(self):
                return not (return_scenario in ('stale_stream', 'persistent_conflict')
                            and len(self.initial_calls) == 2)
        robot=Robot(clock,config['robot']);robot.initial_calls=[]
        if starting_joints is not None:
            robot.joint_deg = np.asarray(starting_joints, dtype=float)
        robot.stop_confirmation_timeout_s=2.5
        source=MagicMock()
        source.read.return_value=hardware.XRFrame(1,np.array([.2,.5,-.3,0,0,0,1.]),0.,0.)
        source.refresh.side_effect=lambda frame,**kwargs:frame
        source.read_motion_controls.return_value=dict(valid=False)
        source.read_left_controls.return_value=dict(valid=False)
        if return_scenario:
            tick = 0
            left_reads = 0

            def read_right():
                nonlocal tick, left_reads
                tick += 1
                left_reads = 0
                stopping_scenario = return_scenario in ('await_stop', 'cancel_before_stop', 'trigger_while_queued')
                grip = stopping_scenario and (10 <= tick < 15 or return_scenario == 'cancel_before_stop' and tick == 18)
                trigger = stopping_scenario and tick == 8
                return hardware.XRFrame(tick, np.array([.2,.5,-.3,0,0,0,1.]), float(grip), float(trigger))

            def read_left(*, for_return_home=False):
                nonlocal left_reads
                left_reads += 1
                pressed = tick < 6 or tick == 15
                if return_scenario == 'arrival':
                    pressed = tick < 6 or 15 <= tick < 36
                elif return_scenario == 'short_tap':
                    # The first poll of one loop sees the press, the second
                    # sees its release before the MoveJ admission check.
                    pressed = tick < 6 or tick == 15 and left_reads == 2
                left_pose_tick = 1 if return_scenario == 'still_hand' else tick
                conflict = ((return_scenario == 'transient_conflict' and tick == 19)
                            or (return_scenario == 'persistent_conflict' and tick >= 19))
                stamp = min(tick * 4 + left_reads, 70) if return_scenario == 'stale_stream' else tick * 4 + left_reads
                return dict(valid=not conflict and (tick != 19 or return_scenario != 'disconnect'),
                    coherence_miss=conflict, timestamp_ns=stamp, pc_read_ns=clock.monotonic_ns(),
                    grip=float(pressed), trigger=float(return_scenario in ('trigger', 'trigger_while_queued') and tick >= 19),
                    x=False, y=False, return_home_pose=(.2+left_pose_tick*.001,.5,-.3,0.,0.,0.,1.))

            source.read.side_effect = read_right
            source.read_left_controls.side_effect = read_left
            source.read_motion_controls.side_effect = lambda: dict(valid=True, timestamp_ns=tick,
                pc_read_ns=clock.monotonic_ns(), left_axis=(0., 0.), right_axis=(0., 0.), left_y=False)
        worker=MagicMock()
        worker.start.return_value=dict(bootstrap_phase='READY',tool_voltage_type=2,
            state=dict(enable_state=1,status=1,error=0,mode=1,actpos=1000,current_force=24,temperature=30))
        worker.poll.return_value=worker.close.return_value=[]
        episodes=MagicMock()
        episodes.status=dict(state='IDLE',mode='rgb',camera_state='READY',session_stop_requested=False)
        if return_scenario in ('trigger', 'trigger_while_queued'):
            def observe_controls(left):
                if left.get('trigger', 0.) > .5:
                    episodes.status.update(session_stop_requested=True, session_stop_requested_ns=clock.monotonic_ns())
            episodes.observe_controls.side_effect = observe_controls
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
                result=run_live(config,enable_motion=enable_motion,seconds=.9 if return_scenario else .06)
            path,=(Path(temporary)/'default').glob('*/session-*')
            meta=json.loads((path/'session.json').read_text())
            if return_scenario:
                meta['test_events'] = [json.loads(line) for line in (path/'events.jsonl').read_text().splitlines()]
        return result,robot,episodes,meta

    def test_legacy_config_reaches_initial_pose_without_canfd_or_automatic_recording(self):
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

    def test_startup_without_movej_prewarm_uses_current_joints_and_waits_for_recording(self):
        starting_joints = [3, -5, 7, 2, 1, -4]
        result, robot, episodes, meta = self.runtime(
            move_on_startup=False, expert_data=True, starting_joints=starting_joints)
        self.assertEqual(robot.joint_deg.tolist(), starting_joints)
        self.assertEqual(robot.initial_calls, [])
        self.assertEqual(robot.sent_times, [])
        self.assertEqual(result.get('initial_movej_tx', 0), 0)
        self.assertEqual(result['arm_tx'], 0)
        episodes.prewarm_camera.assert_called_once()
        episodes.request_start.assert_not_called()
        self.assertTrue(meta['camera_preparation']['camera_prewarmed'])
        self.assertEqual(meta['rows'], 0)

    def test_left_grip_sends_exactly_one_movej_when_startup_movej_is_disabled(self):
        result, robot, _, meta = self.runtime(move_on_startup=False, return_scenario='tap')
        self.assertEqual(result.get('initial_movej_tx', 0), 0)
        self.assertEqual(len(robot.initial_calls), 1)
        self.assertEqual(robot.initial_calls[0].tolist(), TARGET.tolist())
        self.assertEqual(robot.initial_speed_percent, 5)
        events = meta['test_events']
        self.assertFalse(any(e['event'] == 'initial_movej_requested' for e in events))
        started, = [e for e in events if e['event'] == 'return_home_started']
        finished, = [e for e in events if e['event'] == 'return_home_finished']
        self.assertEqual(started['speed_percent'], 5)
        self.assertEqual(finished['reason'], 'arrived')

    def test_read_only_run_can_prewarm_but_never_moves_initial_joints(self):
        result,robot,episodes,meta=self.runtime(enable_motion=False)
        self.assertEqual(robot.initial_calls,[])
        self.assertEqual(result['arm_tx']+result['gripper_tx']+result['stop_tx'],0)
        episodes.prewarm_camera.assert_called_once()
        episodes.request_start.assert_not_called()

    def test_one_press_sends_one_movej_and_arrives_after_release(self):
        for scenario in ('arrival', 'tap', 'short_tap', 'still_hand', 'transient_conflict'):
            with self.subTest(scenario=scenario):
                result, robot, _, meta = self.runtime(return_scenario=scenario)
                self.assertEqual(len(robot.initial_calls), 2)
                self.assertEqual(robot.initial_calls[1].tolist(), TARGET.tolist())
                self.assertEqual(robot.sent_times, [])
                events = meta['test_events']
                started, = [event for event in events if event['event'] == 'return_home_started']
                finished, = [event for event in events if event['event'] == 'return_home_finished']
                self.assertEqual(finished['reason'], 'arrived')
                self.assertGreaterEqual(finished['pc_monotonic_ns']-started['pc_monotonic_ns'], 200_000_000)
                self.assertFalse(any(event['event'] == 'return_home_stop_requested' for event in events))
                self.assertEqual(result['gripper_tx'], 0)

    def test_invalid_left_input_stops_return_after_grip_is_released(self):
        for scenario in ('disconnect', 'stale_stream', 'persistent_conflict'):
            with self.subTest(scenario=scenario):
                _, robot, _, meta = self.runtime(return_scenario=scenario)
                self.assertEqual(len(robot.initial_calls), 2)
                events = meta['test_events']
                stop, = [event for event in events if event['event'] == 'return_home_stop_requested']
                finished, = [event for event in events if event['event'] == 'return_home_finished']
                confirmed = next(event for event in events if event['event'] == 'stop_confirmed')
                self.assertEqual(stop['reason'], 'left_controller_input_stale')
                self.assertGreaterEqual(finished['pc_monotonic_ns'], confirmed['pc_monotonic_ns'])

    def test_tap_waits_for_existing_stop_then_starts_movej_once(self):
        _, robot, _, meta = self.runtime(return_scenario='await_stop')
        self.assertEqual(len(robot.initial_calls), 2)
        events = meta['test_events']
        request, = [event for event in events if event['event'] == 'return_home_requested']
        started, = [event for event in events if event['event'] == 'return_home_started']
        stop = next(event for event in events if event['event'] == 'stop_confirmed')
        self.assertLess(request['pc_monotonic_ns'], stop['pc_monotonic_ns'])
        self.assertLess(stop['pc_monotonic_ns'], started['pc_monotonic_ns'])
        self.assertEqual(started['requested_ns'], request['pc_monotonic_ns'])

    def test_queued_homing_cancels_on_reengagement_or_recording_end(self):
        for scenario in ('cancel_before_stop', 'trigger_while_queued'):
            with self.subTest(scenario=scenario):
                _, robot, _, meta = self.runtime(return_scenario=scenario)
                self.assertEqual(len(robot.initial_calls), 1)
                names = [event['event'] for event in meta['test_events']]
                self.assertIn('return_home_requested', names)
                self.assertIn('return_home_request_cancelled' if scenario == 'cancel_before_stop'
                              else 'recording_session_stop_requested', names)

    def test_recording_trigger_preempts_return_and_keeps_camera_until_stop(self):
        result, robot, episodes, meta = self.runtime(return_scenario='trigger')
        self.assertEqual(result['result'], 'recording_stop')
        self.assertEqual(len(robot.initial_calls), 2)
        finished = next(event for event in meta['test_events'] if event['event'] == 'return_home_finished')
        confirmed = next(event for event in meta['test_events'] if event['event'] == 'stop_confirmed')
        self.assertEqual(finished['reason'], 'session_ended')
        self.assertGreaterEqual(finished['pc_monotonic_ns'], confirmed['pc_monotonic_ns'])
        self.assertGreaterEqual(episodes.request_stop.call_args.kwargs['timestamp_ns'], finished['pc_monotonic_ns'])


if __name__=='__main__':unittest.main()
