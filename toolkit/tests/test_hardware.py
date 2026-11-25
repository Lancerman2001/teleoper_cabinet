"""Mock every network/device endpoint; use the real offline algorithm only."""
from copy import deepcopy
import json
from pathlib import Path
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import numpy as np
from Robotic_Arm import rm_robot_interface as vendor

from teleop_toolkit.hardware import InputUnavailable, RealManBackend, RearmEvidenceExpired, XrSource
from teleop_toolkit.math3d import Pose


FIXTURE = json.loads((Path(__file__).parent / "fixtures/controller_dh.json").read_text())


class FakeArm:
    arm_dof = 6

    def __init__(self):
        sample = FIXTURE["samples"][1]
        self.state = {"joint": sample["joint_deg"][:], "pose": sample["tcp_pose"][:],
                      "err": {"err_len": 1, "err": ["0"]}}
        self.writes = []
        self.deleted = 0
        self.dh_code = 0
        self.gripper_enabled = True

    def rm_create_robot_arm(self, ip, port):
        return SimpleNamespace(id=1)

    def rm_get_arm_software_info(self):
        return 0, {"product_version": "RML63III-6FB"}

    def rm_get_current_work_frame(self):
        return 0, {"name": "World", "pose": [0] * 6}

    def rm_get_current_tool_frame(self):
        return 0, {"name": "Arm_Tip", "pose": [0] * 6}

    def rm_get_DH_data(self):
        return self.dh_code, deepcopy(FIXTURE["dh"])

    def rm_get_joint_min_pos(self):
        return 0, [-178] * 5 + [-360]

    def rm_get_joint_max_pos(self):
        return 0, [178, 178, 145, 178, 178, 360]

    def rm_get_arm_run_mode(self):
        return 0, 1

    def rm_get_joint_en_state(self):
        return 0, [1] * 6

    def rm_get_current_arm_state(self):
        return 0, deepcopy(self.state)

    def rm_get_gripper_state(self):
        return 0, {"actpos": 1000, "error": 0, "enable_state": int(self.gripper_enabled),
                   "status": int(self.gripper_enabled)}

    def rm_movej_canfd(self, *args, **kwargs):
        self.writes.append(("joint", args, kwargs))
        return 0

    def rm_movep_canfd(self, *args, **kwargs):
        self.writes.append(("pose", args, kwargs))
        return 0

    def rm_set_gripper_position(self, *args, **kwargs):
        self.writes.append(("gripper", args, kwargs))
        return 0

    def rm_get_arm_current_trajectory(self):
        return dict(return_code=0, trajectory_type=0, data=self.state['joint'][:])

    def rm_movej(self, *args, **kwargs):
        self.writes.append(('movej', args, kwargs))
        return 0

    def rm_set_arm_slow_stop(self):
        self.writes.append(("stop", (), {}))
        return 0

    def rm_set_arm_stop(self):
        self.writes.append(("quick_stop", (), {}))
        return 0

    def rm_delete_robot_arm(self):
        self.deleted += 1
        return 0

    def rm_destroy(self):
        return 0


class BackendTests(unittest.TestCase):
    def test_initial_movej_is_one_nonblocking_unblended_degree_command(self):
        backend, arm = self.backend(motion=True)
        backend.connect()
        backend.move_initial_joints([99, 8, -153, 3, 58, 0])
        self.assertEqual(arm.writes, [('movej', ([99., 8., -153., 3., 58., 0.],),
            dict(v=5, r=0, connect=0, block=0))])
        self.assertTrue(backend._joint_command_attempted)

    def test_initial_movej_rejects_read_only_limit_speed_busy_and_stop_latch(self):
        backend, arm = self.backend(motion=True)
        backend.connect()
        target = [99, 8, -153, 3, 58, 0]
        for joints, speed in (([180, 8, -153, 3, 58, 0], 5), (target, 0), (target, 11), (target, True)):
            with self.subTest(joints=joints, speed=speed), self.assertRaises(ValueError):
                backend.move_initial_joints(joints, speed_percent=speed)
        with patch.object(arm, 'rm_get_arm_current_trajectory', return_value=dict(return_code=0, trajectory_type=1)):
            with self.assertRaisesRegex(RuntimeError, '正在规划'):
                backend.move_initial_joints(target)
        backend._arm_stop_latched = True
        with self.assertRaises(PermissionError):backend.move_initial_joints(target)
        backend._arm_stop_latched = False
        backend.motion_enabled = False
        with self.assertRaises(PermissionError):backend.move_initial_joints(target)
        self.assertEqual(arm.writes, [])

    def test_initial_movej_failed_ack_still_marks_an_attempt_and_never_falls_back_to_canfd(self):
        backend, arm = self.backend(motion=True)
        backend.connect()
        with patch.object(arm, 'rm_movej', return_value=-1) as movej:
            with self.assertRaisesRegex(RuntimeError, 'rm_movej failed'):
                backend.move_initial_joints([99, 8, -153, 3, 58, 0])
        movej.assert_called_once()
        self.assertTrue(backend._joint_command_attempted)
        self.assertEqual(arm.writes, [])

    def backend(self, motion=False, arm=None, *, stop_timeout_s=1.):
        arm = FakeArm() if arm is None else arm
        sdk = SimpleNamespace(RoboticArm=lambda mode: arm,
            rm_thread_mode_e=vendor.rm_thread_mode_e, Algo=vendor.Algo,
            rm_robot_arm_model_e=vendor.rm_robot_arm_model_e, rm_force_type_e=vendor.rm_force_type_e,
            rm_dh_t=vendor.rm_dh_t, rm_frame_t=vendor.rm_frame_t,
            rm_inverse_kinematics_params_t=vendor.rm_inverse_kinematics_params_t)
        backend = RealManBackend({"ip": "mock.invalid", "port": 8080, "model": "RML63III-6FB"},
                                 motion, sdk=sdk, stop_confirmation_timeout_s=stop_timeout_s)
        self.addCleanup(backend.close)
        return backend, arm

    def stopping_backend(self, motion=True, *, arm_command=True):
        backend, arm = self.backend(motion=motion)
        backend.config.update(stop_mode='quick', stop_hold_current_joint=False)
        backend.connect()
        if motion and arm_command:
            backend.send_joint(arm.state['joint'])
            arm.writes.clear()
        return backend, arm

    def test_connect_uses_controller_dh_and_accepts_normal_string_zero(self):
        backend, arm = self.backend()
        info = backend.connect()
        self.assertEqual(info["algorithm_parameter_source"], "controller_DH")
        self.assertTrue(info["fk_check"]["passed"])
        self.assertLess(info["fk_check"]["position_error_m"], .0001)
        self.assertEqual(backend.read().gripper["actpos"], 1000)
        self.assertEqual(arm.writes, [])

    def test_dry_run_blocks_joint_pose_gripper_and_stop_independently(self):
        backend, arm = self.backend()
        backend.connect()
        snapshot = backend.read()
        for method, args in ((backend.send_joint, [snapshot.joint_deg]), (backend.send_pose, [snapshot.pose]),
                             (backend.set_gripper, [1]), (backend.stop, []), (backend.stop_all, [])):
            with self.subTest(method=method.__name__):
                with self.assertRaises(PermissionError):
                    method(*args)
        self.assertEqual(arm.writes, [])

    def test_seeded_ik_is_usable_with_actual_controller_parameters(self):
        backend, _ = self.backend()
        backend.connect()
        current = backend.read().joint_deg
        initial = backend.fk(current)
        result = backend.solve_ik(Pose(initial.position + [.0001, -.0001, 0], initial.quaternion), current)
        self.assertIsNotNone(result)
        self.assertLess(np.max(np.abs(result - current)), 1)

    def test_ik_geometric_failure_and_parameter_error_are_distinct(self):
        backend, _ = self.backend()
        backend.connect()
        snapshot = backend.read()
        with patch.object(backend.algorithm, "rm_algo_inverse_kinematics", return_value=(1, [0] * 6)):
            self.assertIsNone(backend.solve_ik(snapshot.pose, snapshot.joint_deg))
        with patch.object(backend.algorithm, "rm_algo_inverse_kinematics", return_value=(-2, [0] * 6)):
            with self.assertRaisesRegex(RuntimeError, "algorithm error"):
                backend.solve_ik(snapshot.pose, snapshot.joint_deg)

    def test_partial_connection_failure_closes_mock_network_handle(self):
        arm = FakeArm()
        arm.dh_code = 1
        backend, _ = self.backend(arm=arm)
        with self.assertRaisesRegex(RuntimeError, "DH"):
            backend.connect()
        self.assertEqual(arm.deleted, 1)
        self.assertFalse(backend.connected)
        self.assertEqual(arm.writes, [])

    def test_controller_nonzero_or_malformed_errors_are_rejected(self):
        for code in ("24", "bad", False, None):
            with self.subTest(code=code):
                arm = FakeArm()
                arm.state["err"] = {"err_len": 1, "err": [code]}
                backend, _ = self.backend(arm=arm)
                with self.assertRaisesRegex(RuntimeError, "errors"):
                    backend.connect()
                self.assertEqual(arm.writes, [])

    def test_motion_rejects_fk_disagreement_before_any_actuator(self):
        arm = FakeArm()
        arm.state["pose"][0] += .03
        backend, _ = self.backend(motion=True, arm=arm)
        with self.assertRaisesRegex(RuntimeError, "FK disagrees"):
            backend.connect()
        self.assertEqual(arm.writes, [])
        self.assertEqual(arm.deleted, 1)

    def test_local_joint_limits_guard_sdk_call(self):
        backend, arm = self.backend(motion=True)
        backend.connect()
        q = backend.read().joint_deg.copy()
        q[0] = 1000
        with self.assertRaises(ValueError):
            backend.send_joint(q)
        self.assertEqual(arm.writes, [])

    def test_offline_gripper_cannot_receive_open_close_commands(self):
        arm = FakeArm()
        arm.gripper_enabled = False
        backend, _ = self.backend(motion=True, arm=arm)
        backend.connect()
        with self.assertRaisesRegex(RuntimeError, "离线"):
            backend.set_gripper(1)
        self.assertEqual(arm.writes, [])

    def test_closed_gripper_feedback_preserves_raw_value_and_records_opening(self):
        backend, arm = self.backend()
        feedback = dict(mode=2, actpos=-4, status=1, enable_state=1, error=0)
        with patch.object(arm, "rm_get_gripper_state", return_value=(0, feedback)):
            backend.connect()
            recorded = backend.read().gripper
        self.assertEqual((recorded["mode"], recorded["opening"], recorded["actpos"],
                          recorded["closed_zero_offset"]), (2, 1, -4, -5))

    def test_stop_all_holds_only_a_gripper_commanded_by_this_session(self):
        backend, arm = self.backend(motion=True)
        backend.connect()
        backend.stop_all()
        self.assertEqual([write[0] for write in arm.writes], ["stop"])
        arm.writes.clear()
        backend.set_gripper(1)
        backend.stop_all()
        self.assertEqual([write[0] for write in arm.writes], ["gripper", "stop", "gripper"])
        self.assertEqual(arm.writes[-1][1][0], 1000)

    def test_quick_stop_uses_non_resumable_controller_stop_without_slow_fallback(self):
        backend, arm = self.backend(motion=True)
        backend.config['stop_mode'] = 'quick'
        info = backend.connect()
        backend.stop()
        self.assertEqual(info['stop_mode'], 'quick')
        self.assertEqual([w[0] for w in arm.writes], ['quick_stop'])
        arm.rm_set_arm_stop = lambda: -2
        with self.assertRaisesRegex(RuntimeError, 'Quick stop failed'):
            backend.stop()
        self.assertNotIn('stop', [w[0] for w in arm.writes])

    def test_quick_stop_is_still_disabled_in_read_only_mode(self):
        backend, arm = self.backend(motion=False)
        backend.config['stop_mode'] = 'quick'
        backend.connect()
        with self.assertRaises(PermissionError):
            backend.stop()
        self.assertEqual(arm.writes, [])

    def test_joint_hold_option_requires_boolean_and_quick_stop_without_importing_sdk(self):
        for config in ({'stop_hold_current_joint': True},
                       {'stop_mode': 'slow', 'stop_hold_current_joint': True},
                       {'stop_mode': 'quick', 'stop_hold_current_joint': True},
                       {'stop_mode': 'quick', 'stop_hold_current_joint': 1},
                       {'stop_mode': 'quick', 'stop_hold_current_joint': 'true'}):
            with self.subTest(config=config), patch('teleop_toolkit.hardware.importlib.import_module') as imported:
                with self.assertRaisesRegex(ValueError, 'stop_hold_current_joint'):
                    RealManBackend(config, motion_enabled=True)
                imported.assert_not_called()

    def confirmation(self, backend):
        from teleop_toolkit.stop_monitor import StopMonitor
        ack = backend.last_stop_report['stop_sdk_returned_ns']
        monitor = StopMonitor()
        monitor.request(backend.last_stop_report['stop_started_ns'] - 1, backend.read().joint_deg)
        events = []
        for i in range(7):
            stamp = ack + i * 20_000_000
            events += monitor.observe(backend.read().joint_deg, stamp, sample_timestamp_ns=stamp)
        return events[-1]

    def test_stop_never_reads_or_sends_a_feedback_hold_target(self):
        backend, arm = self.stopping_backend()
        with patch.object(backend, 'read', side_effect=AssertionError('Stop only requests stop')):
            report = backend.stop()
        self.assertEqual([w[0] for w in arm.writes], ['quick_stop'])
        self.assertEqual(report['type'], 'stop_without_target')
        self.assertFalse(report['hold_attempted'] or report['hold_succeeded'])
        self.assertIsNotNone(report['stop_sdk_returned_ns'])
        self.assertIs(report, backend.last_stop_report)

    def test_after_stop_joint_and_pose_targets_are_both_blocked(self):
        backend, arm = self.stopping_backend()
        snapshot = backend.read()
        backend.stop()
        for send, target in [(backend.send_joint, snapshot.joint_deg), (backend.send_pose, snapshot.pose)]:
            with self.subTest(send=send.__name__), self.assertRaises(PermissionError):
                send(target)
        self.assertEqual([w[0] for w in arm.writes], ['quick_stop'])

    def test_stop_ack_alone_cannot_rearm(self):
        backend, arm = self.stopping_backend()
        report = backend.stop()
        for evidence in (None, {}, report, {'event': 'stop_confirmed'}):
            with self.subTest(evidence=evidence), self.assertRaises(PermissionError):
                backend.resume_arm_motion(evidence)
        self.assertTrue(backend._arm_stop_latched)
        self.assertEqual([w[0] for w in arm.writes], ['quick_stop'])

    def test_verified_rearm_clears_only_local_lock_without_sending_target(self):
        backend, arm = self.stopping_backend()
        backend.stop()
        event = self.confirmation(backend)
        with patch('teleop_toolkit.hardware.time.monotonic_ns', return_value=event['pc_monotonic_ns']+1):
            backend.resume_arm_motion(event)
        self.assertFalse(backend._arm_stop_latched)
        self.assertEqual([w[0] for w in arm.writes], ['quick_stop'])
        backend.send_joint(arm.state['joint'])
        self.assertEqual([w[0] for w in arm.writes], ['quick_stop', 'joint'])

    def test_two_second_stop_confirmation_can_rearm_after_motion_settles_late(self):
        from teleop_toolkit.stop_monitor import StopMonitor
        backend, arm = self.stopping_backend()
        backend.stop_confirmation_timeout_s = 2.0
        backend.stop()
        report = backend.last_stop_report
        monitor = StopMonitor(timeout_s=2)
        monitor.request(report['stop_started_ns']-1, np.zeros(6))
        monitor.acknowledge(report['stop_sdk_returned_ns'])
        event = None
        ack = report['stop_sdk_returned_ns']
        for i in range(67):
            q = np.zeros(6)
            q[0] = min(i, 59) * .01 if i < 60 else .59
            events = monitor.observe(q, ack+i*20_000_000, sample_timestamp_ns=ack+i*20_000_000)
            if events:
                event = events[0]
                break
        self.assertIsNotNone(event)
        self.assertEqual(event['event'], 'stop_confirmed')
        self.assertGreater(event['elapsed_ms'], 1000)
        with patch('teleop_toolkit.hardware.time.monotonic_ns', return_value=event['pc_monotonic_ns']+1):
            backend.resume_arm_motion(event)
        self.assertFalse(backend._arm_stop_latched)
        self.assertEqual([w[0] for w in arm.writes], ['quick_stop'])

    def test_two_point_five_second_confirmation_can_rearm_after_two_seconds(self):
        from teleop_toolkit.stop_monitor import StopMonitor
        backend, arm = self.backend(motion=True, stop_timeout_s=2.5)
        backend.config.update(stop_mode='quick', stop_hold_current_joint=False)
        backend.connect()
        backend.stop()
        report = backend.last_stop_report
        monitor = StopMonitor(timeout_s=2.5)
        monitor.request(report['stop_started_ns']-1, np.zeros(6))
        monitor.acknowledge(report['stop_sdk_returned_ns'])
        event = None
        ack = report['stop_sdk_returned_ns']
        for i in range(125):
            q = np.zeros(6)
            q[0] = min(i, 109) * .011
            events = monitor.observe(q, ack+i*20_000_000,
                                     sample_timestamp_ns=ack+i*20_000_000)
            if events:
                event = events[0]
                break
        self.assertIsNotNone(event)
        self.assertEqual(event['event'], 'stop_confirmed')
        self.assertGreater(event['elapsed_ms'], 2000)
        self.assertLess(event['elapsed_ms'], 2500)
        with patch('teleop_toolkit.hardware.time.monotonic_ns',
                   return_value=event['pc_monotonic_ns']+1):
            backend.resume_arm_motion(event)
        self.assertFalse(backend._arm_stop_latched)
        self.assertEqual([w[0] for w in arm.writes], ['quick_stop'])

    def test_old_confirmation_cannot_rearm_even_if_stop_generation_matches(self):
        backend, arm = self.stopping_backend()
        backend.stop()
        event = self.confirmation(backend)
        with patch('teleop_toolkit.hardware.time.monotonic_ns', return_value=event['pc_monotonic_ns']+81_000_000):
            with self.assertRaises(RearmEvidenceExpired):
                backend.resume_arm_motion(event)
        self.assertTrue(backend._arm_stop_latched)
        self.assertEqual([w[0] for w in arm.writes], ['quick_stop'])

    def test_rearm_freshness_boundary_retains_latch_and_reports_expiry(self):
        # Reproduce the recorded 81.816675 ms failure without hardware. Valid
        # fresh evidence still clears only the local latch, including at 80 ms.
        for age_ns in (79_000_000, 80_000_000, 80_000_001, 81_816_675):
            with self.subTest(age_ns=age_ns):
                backend, arm = self.stopping_backend()
                backend.stop()
                event = self.confirmation(backend)
                sample = event['confirmed_sample_timestamp_ns']
                now = sample + age_ns
                with patch('teleop_toolkit.hardware.time.monotonic_ns', return_value=now):
                    if age_ns <= 80_000_000:
                        backend.resume_arm_motion(event)
                        self.assertFalse(backend._arm_stop_latched)
                    else:
                        with self.assertRaises(RearmEvidenceExpired) as error:
                            backend.resume_arm_motion(event)
                        self.assertEqual(error.exception.sample_timestamp_ns, sample)
                        self.assertEqual(error.exception.checked_at_ns, now)
                        self.assertEqual(error.exception.age_ns, age_ns)
                        self.assertEqual(error.exception.max_age_ns, 80_000_000)
                        self.assertTrue(backend._arm_stop_latched)
                self.assertEqual([w[0] for w in arm.writes], ['quick_stop'])

    def test_expiry_cannot_hide_corrupt_rearm_evidence(self):
        for field, value in (('window_sample_count', 2),
                             ('max_joint_range_deg', .021),
                             ('event', 'stop_requested')):
            with self.subTest(field=field):
                backend, arm = self.stopping_backend()
                backend.stop()
                event = self.confirmation(backend)
                now = event['confirmed_sample_timestamp_ns'] + 81_816_675
                event[field] = value
                with patch('teleop_toolkit.hardware.time.monotonic_ns', return_value=now):
                    with self.assertRaises(PermissionError) as error:
                        backend.resume_arm_motion(event)
                self.assertNotIsInstance(error.exception, RearmEvidenceExpired)
                self.assertTrue(backend._arm_stop_latched)
                self.assertEqual([w[0] for w in arm.writes], ['quick_stop'])

    def test_future_confirmation_is_invalid_not_recoverable_expiry(self):
        backend, arm = self.stopping_backend()
        backend.stop()
        event = self.confirmation(backend)
        with patch('teleop_toolkit.hardware.time.monotonic_ns',
                   return_value=event['pc_monotonic_ns'] - 1):
            with self.assertRaises(PermissionError) as error:
                backend.resume_arm_motion(event)
        self.assertNotIsInstance(error.exception, RearmEvidenceExpired)
        self.assertTrue(backend._arm_stop_latched)
        self.assertEqual([w[0] for w in arm.writes], ['quick_stop'])

    def test_expired_evidence_from_previous_stop_is_not_recoverable_expiry(self):
        backend, arm = self.stopping_backend()
        backend.stop()
        event = self.confirmation(backend)
        later = event['confirmed_sample_timestamp_ns'] + 81_816_675
        with patch('teleop_toolkit.hardware.time.monotonic_ns', return_value=later):
            backend.stop()
            with self.assertRaises(PermissionError) as error:
                backend.resume_arm_motion(event)
        self.assertNotIsInstance(error.exception, RearmEvidenceExpired)
        self.assertTrue(backend._arm_stop_latched)
        self.assertEqual([w[0] for w in arm.writes], ['quick_stop', 'quick_stop'])

    def test_fresh_rearm_window_requires_a_timely_original_stop_confirmation(self):
        backend, arm = self.stopping_backend()
        backend.stop()
        initial = self.confirmation(backend)
        from teleop_toolkit.stop_monitor import StopMonitor
        later = initial['pc_monotonic_ns']+2_000_000_000
        monitor = StopMonitor()
        monitor.request(later, backend.read().joint_deg)
        events = []
        for i in range(7):
            stamp = later+i*20_000_000
            events += monitor.observe(backend.read().joint_deg, stamp, sample_timestamp_ns=stamp)
        refreshed = events[-1]
        # A new stability window alone cannot erase an expired original stop.
        with patch('teleop_toolkit.hardware.time.monotonic_ns', return_value=refreshed['pc_monotonic_ns']+1):
            with self.assertRaises(PermissionError):
                backend.resume_arm_motion(refreshed)
            proof = dict(refreshed, scope='rearm_stability', initial_stop_confirmation=initial,
                         original_stop_requested_ns=initial['requested_monotonic_ns'])
            backend.resume_arm_motion(proof)
        self.assertFalse(backend._arm_stop_latched)
        self.assertEqual([w[0] for w in arm.writes], ['quick_stop'])

    def test_confirmation_window_must_start_after_stop_ack(self):
        backend, arm = self.stopping_backend()
        backend.stop()
        event = self.confirmation(backend)
        event['window_duration_ms'] += 1
        with patch('teleop_toolkit.hardware.time.monotonic_ns', return_value=event['pc_monotonic_ns']+1):
            with self.assertRaises(PermissionError):
                backend.resume_arm_motion(event)
        self.assertTrue(backend._arm_stop_latched)

    def test_weaker_or_invalid_confirmation_cannot_rearm(self):
        for field,value in [('window_sample_count',2),('window_duration_ms',119),
                            ('max_joint_range_deg',.021),('stable_range_limit_deg',.03),
                            ('window_duration_ms',float('nan')),
                            ('confirmed_sample_timestamp_ns',True)]:
            with self.subTest(field=field):
                backend, arm = self.stopping_backend()
                backend.stop()
                event = self.confirmation(backend)
                event[field] = value
                with patch('teleop_toolkit.hardware.time.monotonic_ns', return_value=event['pc_monotonic_ns']+1):
                    with self.assertRaises(PermissionError):
                        backend.resume_arm_motion(event)
                self.assertTrue(backend._arm_stop_latched)
                self.assertEqual([w[0] for w in arm.writes], ['quick_stop'])

    def test_new_stop_invalidates_old_confirmation(self):
        backend, arm = self.stopping_backend()
        backend.stop()
        event = self.confirmation(backend)
        with patch('teleop_toolkit.hardware.time.monotonic_ns', return_value=event['pc_monotonic_ns']+1):
            backend.stop()
            with self.assertRaises(PermissionError):
                backend.resume_arm_motion(event)
        self.assertTrue(backend._arm_stop_latched)
        self.assertEqual([w[0] for w in arm.writes], ['quick_stop', 'quick_stop'])

    def test_failed_stop_latches_targets_and_retains_failed_ack(self):
        backend, arm = self.stopping_backend()
        with patch.object(arm, 'rm_set_arm_stop', return_value=-2):
            with self.assertRaisesRegex(RuntimeError, 'Quick stop failed') as error:
                backend.stop()
        self.assertIsNone(error.exception.stop_report['stop_sdk_returned_ns'])
        self.assertEqual(error.exception.stop_report['stop_sdk_return_code'], -2)
        with self.assertRaises(PermissionError):
            backend.send_joint(arm.state['joint'])
        with self.assertRaises(PermissionError):
            backend.resume_arm_motion({'event':'stop_confirmed'})
        self.assertEqual(arm.writes, [])

    def test_repeated_cleanup_stops_never_send_canfd_targets(self):
        backend, arm = self.stopping_backend()
        backend.stop()
        backend.stop_all()
        self.assertEqual([w[0] for w in arm.writes], ['quick_stop','quick_stop'])
        self.assertTrue(backend._arm_stop_latched)

    def test_invalid_mutated_legacy_flag_cannot_suppress_a_stop_or_add_target(self):
        backend, arm = self.stopping_backend()
        backend.config['stop_hold_current_joint'] = True
        report = backend.stop()
        self.assertTrue(report['retired_hold_flag_ignored'])
        self.assertEqual([w[0] for w in arm.writes], ['quick_stop'])

    def test_failed_joint_send_still_requires_stop_without_another_target(self):
        backend, arm = self.stopping_backend(arm_command=False)
        with patch.object(arm, 'rm_movej_canfd', return_value=-1):
            with self.assertRaisesRegex(RuntimeError, 'rm_movej_canfd failed'):
                backend.send_joint(arm.state['joint'])
        self.assertTrue(backend._joint_command_attempted)
        backend.stop()
        self.assertEqual([w[0] for w in arm.writes], ['quick_stop'])

    def test_reconnect_does_not_reuse_old_stop_evidence(self):
        backend, arm = self.stopping_backend()
        backend.stop()
        event = self.confirmation(backend)
        backend.close()
        backend.connect()
        self.assertFalse(backend._joint_command_attempted or backend._arm_stop_latched)
        self.assertIsNone(backend.last_stop_report)
        with self.assertRaises(PermissionError):
            backend.resume_arm_motion(event)

    def test_slow_stop_also_blocks_arm_targets_without_adding_hold(self):
        backend, arm = self.backend(motion=True)
        backend.connect()
        report = backend.stop()
        self.assertEqual(report['stop_mode'], 'slow')
        self.assertFalse(report['hold_attempted'])
        with self.assertRaises(PermissionError):
            backend.send_joint(arm.state['joint'])
        self.assertEqual([w[0] for w in arm.writes], ['stop'])

    def test_readonly_mode_cannot_resume_or_stop(self):
        backend, arm = self.stopping_backend(motion=False)
        with self.assertRaises(PermissionError):
            backend.stop()
        with self.assertRaises(PermissionError):
            backend.resume_arm_motion({})
        self.assertEqual(arm.writes, [])

    def test_losing_real_mode_during_session_blocks_next_feedback_cycle(self):
        backend, arm = self.backend(motion=True)
        backend.connect()
        arm.rm_get_arm_run_mode = lambda: (0, 0)
        backend._execution_status_cache["sampled_at_monotonic_ns"] -= 100_000_000
        with self.assertRaisesRegex(RuntimeError, "left real mode"):
            backend.read()
        self.assertEqual(arm.writes, [])

    def test_joint_disablement_during_session_is_detected_without_controller_error(self):
        backend, arm = self.backend(motion=True)
        backend.connect()
        arm.rm_get_joint_en_state = lambda: (0, [1, 1, 0, 1, 1, 1])
        backend._execution_status_cache["sampled_at_monotonic_ns"] -= 100_000_000
        with self.assertRaisesRegex(RuntimeError, "became disabled"):
            backend.read()
        self.assertEqual(arm.writes, [])

    def test_read_only_reports_changed_execution_status_without_actuation(self):
        backend, arm = self.backend(motion=False)
        backend.connect()
        arm.rm_get_arm_run_mode = lambda: (0, 0)
        arm.rm_get_joint_en_state = lambda: (0, [0] * 6)
        backend._execution_status_cache["sampled_at_monotonic_ns"] -= 100_000_000
        status = backend.read().execution_status
        self.assertEqual(status["run_mode"], 0)
        self.assertEqual(status["joint_enable"], [0] * 6)
        self.assertGreater(status["sampled_at_monotonic_ns"], 0)
        self.assertEqual(arm.writes, [])

    def test_execution_status_read_failure_is_not_treated_as_previous_good_state(self):
        backend, arm = self.backend(motion=True)
        backend.connect()
        arm.rm_get_arm_run_mode = lambda: (-2, 1)
        backend._execution_status_cache["sampled_at_monotonic_ns"] -= 100_000_000
        with self.assertRaisesRegex(RuntimeError, "rm_get_arm_run_mode failed"):
            backend.read()
        self.assertEqual(arm.writes, [])

    def test_unsupported_model_rejected_without_sdk_import(self):
        with patch("teleop_toolkit.hardware.importlib.import_module") as imported:
            with self.assertRaises(ValueError):
                RealManBackend({"model": "unknown"})
            XrSource()
            imported.assert_not_called()


class XRTests(unittest.TestCase):
    def source(self, pose=None):
        self.connected = self.closed = 0

        def initialized():
            self.connected += 1

        def closed():
            self.closed += 1

        sdk = SimpleNamespace(init=initialized, close=closed,
            get_right_controller_pose=lambda: [.2, .3, -.1, 0, 0, 0, 1] if pose is None else pose,
            get_right_grip=lambda: 0, get_right_trigger=lambda: .5,
            get_A_button=lambda: False, get_B_button=lambda: True, get_time_stamp_ns=lambda: 42_000_000)
        source = XrSource(sdk=sdk)
        self.addCleanup(source.close)
        return source

    def test_xr_lifecycle_and_buttons(self):
        source = self.source()
        self.assertEqual(self.connected, 0)
        source.connect()
        frame = source.read()
        self.assertEqual(frame.right_trigger, .5)
        self.assertTrue(frame.right_b)
        source.close()
        self.assertEqual(self.closed, 1)

    def test_zero_quaternion_and_default_pose_are_unavailable(self):
        for pose in ([.2, .3, -.1, 0, 0, 0, 0], [0, 0, 0, 0, 0, 0, 1]):
            with self.subTest(pose=pose):
                source = self.source(pose)
                source.connect()
                with self.assertRaises(InputUnavailable):
                    source.read()


if __name__ == "__main__":
    unittest.main()
