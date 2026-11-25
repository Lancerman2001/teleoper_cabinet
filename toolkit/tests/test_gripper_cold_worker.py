"""Cold-start uses a fake SDK and real IPC; no SDK import or device access."""
import json
from pathlib import Path
import tempfile
import time
from types import SimpleNamespace
import unittest
from unittest.mock import patch

from teleop_toolkit.gripper_worker import GripperWorker, _SDKDriver, _cold_state_kind


ZERO = dict(enable_state=0, status=0, error=0, mode=0,
            current_force=0, temperature=0, actpos=0)
READY = dict(enable_state=1, status=1, error=0, mode=1,
             current_force=0, temperature=25, actpos=1000)


class FakeArm:
    def __init__(self, config):
        self.config = config
        self.voltage = config.get('voltage', 2)
        self.state = dict(READY if config.get('ready') else ZERO)
        self.state_reads = self.protocol_reads = 0
        self.jaw_attempted = False

    def trace(self, method, **fields):
        path = self.config.get('trace_path')
        if path:
            with Path(path).open('a', encoding='utf-8') as stream:
                stream.write(json.dumps(dict(method=method, **fields)) + '\n')

    def rm_create_robot_arm(self, ip, port):
        self.trace('connect')
        return SimpleNamespace(id=1)

    def rm_get_arm_software_info(self):
        return 0, {'product_version': 'RML63III-6FB'}

    def rm_get_tool_rs485_mode(self):
        self.protocol_reads += 1
        if self.config.get('protocol_changes') and self.protocol_reads > 1:
            return {'return_code': 0, 'mode': 1, 'baudrate': 115200}
        return {'return_code': 0, 'mode': self.config.get('protocol_mode', 0),
                'baudrate': self.config.get('baudrate', 115200)}

    def rm_get_rm_plus_mode(self):
        return self.config.get('plus_return', 0), self.config.get('plus_mode', 0)

    def rm_get_tool_voltage(self):
        time.sleep(self.config.get('voltage_read_delay_s', 0))
        return 0, self.voltage

    def rm_set_tool_voltage(self, voltage_type):
        self.trace('set_voltage', value=voltage_type)
        time.sleep(self.config.get('voltage_write_delay_s', 0))
        if self.config.get('fail_voltage'):
            return 1
        self.voltage = voltage_type
        return 0

    def rm_get_gripper_state(self):
        self.state_reads += 1
        if self.config.get('lose_ready') and self.state_reads >= 4:
            self.state = dict(ZERO)
        if self.jaw_attempted and self.config.get('jaw_error'):
            self.state = dict(ZERO, error=4)
        return 0, self.state.copy()

    def rm_set_gripper_position(self, position, *, block, timeout):
        self.trace('set_position', value=position)
        self.jaw_attempted = True
        if self.config.get('fail_jaw'):
            return 1
        if not self.config.get('never_ready'):
            self.state = dict(READY, actpos=position)
        return 0

    def rm_delete_robot_arm(self):
        self.trace('disconnect')
        return 0


class FakeSDKDriver(_SDKDriver):
    def connect(self):
        fake = SimpleNamespace(
            rm_thread_mode_e=SimpleNamespace(RM_TRIPLE_MODE_E=3),
            RoboticArm=lambda mode: FakeArm(self.config))
        with patch('teleop_toolkit.gripper_worker.importlib.import_module', return_value=fake):
            return super().connect()


class ColdWorkerTests(unittest.TestCase):
    def setUp(self):
        self.directory = tempfile.TemporaryDirectory()
        self.workers = []
        self.traces = {}

    def tearDown(self):
        for worker in self.workers:
            if not worker._closed:
                worker.close(hold=False, timeout_s=2.5)
        self.directory.cleanup()

    def worker(self, **settings):
        path = Path(self.directory.name) / f'{len(self.workers)}.jsonl'
        config = dict(ip='no-device.invalid', port=8080, model='RML63III-6FB',
                      gripper_cold_start=True, trace_path=str(path), **settings)
        worker = GripperWorker(config, _driver_factory=FakeSDKDriver)
        self.workers.append(worker)
        self.traces[worker] = path
        metadata = worker.start()
        return worker, metadata

    def writes(self, worker):
        path = self.traces[worker]
        rows = [] if not path.exists() else [json.loads(x) for x in path.read_text().splitlines()]
        return [(x['method'], x['value']) for x in rows if x['method'].startswith('set_')]

    def until(self, worker, predicate, timeout=3):
        events = []
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            events.extend(worker.poll())
            if predicate(events):
                return events
            time.sleep(.004)
        self.fail(f'Expected event missing: {events!r}')

    @staticmethod
    def has(events, name, request_id=None):
        return any(x['event'] == name and (request_id is None or x.get('request_id') == request_id)
                   for x in events)

    def bootstrap(self, worker):
        request = worker.submit_bootstrap(400, deadline_ns=time.monotonic_ns() + 2_000_000_000)
        events = self.until(worker, lambda es: self.has(es, 'gripper_bootstrap_result', request))
        result = next(e for e in events if e['event'] == 'gripper_bootstrap_result'
                      and e['request_id'] == request)
        return result, events

    def test_only_complete_native_zero_cache_is_unknown(self):
        self.assertEqual(_cold_state_kind(dict(ZERO, sampled_at_monotonic_ns=100)), 'UNKNOWN')
        self.assertEqual(_cold_state_kind(READY), 'READY')
        for state in ({}, dict(ZERO, error=1), dict(ZERO, actpos=1),
                      dict(ZERO, status=True), dict(ZERO, temperature=0.), None):
            with self.subTest(state=state), self.assertRaises(RuntimeError):
                _cold_state_kind(state)

    def test_native_connect_is_read_only_and_reports_each_phase(self):
        for settings, expected in (({'voltage': 0}, 'POWER_OFF'), ({}, 'WAIT_INIT_A'),
                                   ({'ready': True}, 'READY')):
            with self.subTest(settings=settings):
                driver = FakeSDKDriver(dict(ip='fake', gripper_cold_start=True, **settings))
                metadata = driver.connect()
                self.assertEqual(metadata['bootstrap_phase'], expected)
                self.assertEqual(metadata['tool_rs485_mode']['mode'], 0)
                self.assertEqual(metadata['rm_plus_mode'], 0)
                self.assertFalse(driver.arm.jaw_attempted)
                self.assertEqual(driver.arm.voltage, settings.get('voltage', 2))
                driver.close()

    def test_incompatible_voltage_protocol_and_getter_failures_are_rejected(self):
        for settings in ({'voltage': 1}, {'voltage': 3}, {'voltage': True},
                         {'protocol_mode': 1}, {'baudrate': 9600},
                         {'plus_mode': 115200}, {'plus_return': -4}):
            with self.subTest(settings=settings):
                driver = FakeSDKDriver(dict(ip='fake', gripper_cold_start=True, **settings))
                with self.assertRaises(RuntimeError):
                    driver.connect()
                self.assertFalse(driver.arm.jaw_attempted)
                driver.close()

    def test_default_driver_keeps_strict_legacy_startup(self):
        unknown = FakeSDKDriver({'ip': 'fake'})
        with self.assertRaisesRegex(RuntimeError, 'not enabled'):
            unknown.connect()
        unknown.close()
        ready = FakeSDKDriver({'ip': 'fake', 'ready': True})
        metadata = ready.connect()
        self.assertNotIn('bootstrap_phase', metadata)
        ready.close()
        worker = GripperWorker({})
        with self.assertRaises(PermissionError):
            worker.submit_bootstrap(400, deadline_ns=time.monotonic_ns() + 1_000_000_000)
        for value in (1, 'true', None):
            with self.subTest(value=value), self.assertRaises(ValueError):
                GripperWorker({'gripper_cold_start': value})

    def test_power_off_requires_two_distinct_a_requests_then_allows_normal_b(self):
        worker, metadata = self.worker(voltage=0)
        self.assertEqual(metadata['bootstrap_phase'], 'POWER_OFF')
        self.assertEqual(self.writes(worker), [])
        first, _ = self.bootstrap(worker)
        self.assertEqual(first['phase'], 'WAIT_INIT_A')
        self.assertTrue(first['supply_write_attempted'])
        self.assertTrue(first['supply_write_succeeded'])
        self.assertFalse(first['jaw_write_attempted'])
        self.assertEqual(self.writes(worker), [('set_voltage', 2)])
        with self.assertRaisesRegex(RuntimeError, 'bootstrap'):
            worker.submit(1, deadline_ns=time.monotonic_ns() + 1_000_000_000)
        second, _ = self.bootstrap(worker)
        self.assertEqual(second['phase'], 'READY')
        self.assertTrue(second['jaw_write_attempted'])
        self.assertTrue(second['jaw_write_succeeded'])
        self.assertFalse(second['supply_write_attempted'])
        request = worker.submit(1, deadline_ns=time.monotonic_ns() + 1_000_000_000)
        self.until(worker, lambda es: self.has(es, 'gripper_completed', request))
        self.assertEqual(self.writes(worker), [('set_voltage', 2), ('set_position', 400), ('set_position', 1)])

    def test_stale_ready_cache_after_power_off_still_requires_second_a_open(self):
        worker, metadata = self.worker(voltage=0, ready=True)
        self.assertEqual(metadata['bootstrap_phase'], 'POWER_OFF')
        first, _ = self.bootstrap(worker)
        self.assertEqual(first['phase'], 'WAIT_INIT_A')
        time.sleep(.15)
        worker.poll()
        self.assertEqual(worker.bootstrap_phase, 'WAIT_INIT_A')
        with self.assertRaisesRegex(RuntimeError, 'bootstrap'):
            worker.submit(1, deadline_ns=time.monotonic_ns() + 1_000_000_000)
        second, _ = self.bootstrap(worker)
        self.assertEqual(second['phase'], 'READY')
        self.assertEqual(self.writes(worker), [('set_voltage', 2), ('set_position', 400)])

    def test_twelve_volt_unknown_survives_idle_then_first_a_opens_once(self):
        worker, metadata = self.worker()
        self.assertEqual(metadata['bootstrap_phase'], 'WAIT_INIT_A')
        events = self.until(worker, lambda es: self.has(es, 'gripper_state'))
        self.assertFalse(self.has(events, 'gripper_fault'))
        self.assertEqual(self.writes(worker), [])
        with self.assertRaisesRegex(RuntimeError, 'bootstrap'):
            worker.submit(1, deadline_ns=time.monotonic_ns() + 1_000_000_000)
        result, _ = self.bootstrap(worker)
        self.assertEqual(result['phase'], 'READY')
        self.assertEqual(self.writes(worker), [('set_position', 400)])

    def test_already_ready_connect_and_bootstrap_have_no_extra_jaw_or_supply_write(self):
        worker, metadata = self.worker(ready=True)
        self.assertEqual(metadata['bootstrap_phase'], 'READY')
        result, _ = self.bootstrap(worker)
        self.assertEqual(result['phase'], 'READY')
        for key in ('supply_write_attempted', 'supply_write_succeeded',
                    'jaw_write_attempted', 'jaw_write_succeeded'):
            self.assertFalse(result[key])
        self.assertEqual(self.writes(worker), [])

    def test_expired_request_and_epoch_cancel_never_write_or_hold_unknown(self):
        worker, _ = self.worker()
        request = worker.submit_bootstrap(400, deadline_ns=time.monotonic_ns() - 1)
        self.until(worker, lambda es: self.has(es, 'gripper_cancelled', request))
        hold = worker.cancel_pending(hold=True)
        self.until(worker, lambda es: self.has(es, 'gripper_cancelled', hold))
        worker.close(hold=True)
        self.assertEqual(self.writes(worker), [])

    def test_expiry_during_fresh_status_read_cannot_write(self):
        worker, _ = self.worker(voltage_read_delay_s=.12)
        request = worker.submit_bootstrap(400, deadline_ns=time.monotonic_ns() + 30_000_000)
        self.until(worker, lambda es: self.has(es, 'gripper_cancelled', request))
        worker.close(hold=True)
        self.assertEqual(self.writes(worker), [])

    def test_cancel_during_supply_call_never_adds_a_delayed_open(self):
        worker, _ = self.worker(voltage=0, voltage_write_delay_s=.2)
        request = worker.submit_bootstrap(400, deadline_ns=time.monotonic_ns() + 1_000_000_000)
        self.until(worker, lambda es: self.has(es, 'gripper_started', request))
        worker.cancel_pending(hold=True)
        events = self.until(worker, lambda es: self.has(es, 'gripper_bootstrap_result', request))
        result = next(e for e in events if e['event'] == 'gripper_bootstrap_result')
        self.assertFalse(result['jaw_write_attempted'])
        worker.close(hold=True)
        self.assertEqual(self.writes(worker), [('set_voltage', 2)])

    def test_supply_failure_reports_attempt_without_jaw_or_fake_ready(self):
        worker, _ = self.worker(voltage=0, fail_voltage=True)
        result, events = self.bootstrap(worker)
        self.assertEqual(result['phase'], 'FAULT')
        self.assertTrue(result['supply_write_attempted'])
        self.assertFalse(result['supply_write_succeeded'])
        self.assertFalse(result['jaw_write_attempted'])
        self.assertTrue(result['error'])
        worker.close(hold=True)
        self.assertEqual(self.writes(worker), [('set_voltage', 2)])

    def test_jaw_failure_and_error_confirmation_never_report_ready(self):
        for settings in ({'fail_jaw': True}, {'jaw_error': True}):
            with self.subTest(settings=settings):
                worker, _ = self.worker(**settings)
                result, events = self.bootstrap(worker)
                self.assertEqual(result['phase'], 'FAULT')
                self.assertTrue(result['jaw_write_attempted'])
                self.assertEqual(result['jaw_write_succeeded'], not settings.get('fail_jaw', False))
                self.assertFalse(result['supply_write_attempted'])
                self.assertTrue(result['error'])
                worker.close(hold=True)
                self.assertEqual(self.writes(worker), [('set_position', 400)])

    def test_unknown_after_jaw_command_times_out_instead_of_becoming_ready(self):
        worker, _ = self.worker(never_ready=True)
        result, events = self.bootstrap(worker)
        self.assertEqual(result['phase'], 'FAULT')
        self.assertIn('1.5s', result['error'])
        self.assertTrue(result['jaw_write_succeeded'])
        worker.close(hold=True)
        self.assertEqual(self.writes(worker), [('set_position', 400)])

    def test_ready_feedback_loss_is_a_fault_not_another_cold_start(self):
        worker, _ = self.worker(ready=True, lose_ready=True)
        events = self.until(worker, lambda es: self.has(es, 'gripper_fault'))
        self.assertTrue(any('lost its confirmed' in e.get('error', '') for e in events))
        worker.close(hold=True)
        self.assertEqual(self.writes(worker), [])

    def test_protocol_change_before_bootstrap_fault_reports_zero_actuator_attempts(self):
        worker, _ = self.worker(protocol_changes=True)
        # A background status read may detect the incompatible protocol first;
        # either ordering must fault before any write.
        if not worker._failure:
            try:
                worker.submit_bootstrap(400, deadline_ns=time.monotonic_ns() + 1_000_000_000)
            except RuntimeError:
                pass
        self.until(worker, lambda es: self.has(es, 'gripper_fault'))
        worker.close(hold=True)
        self.assertEqual(self.writes(worker), [])


if __name__ == '__main__':
    unittest.main()
