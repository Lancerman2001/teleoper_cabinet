"""A/B-only cold-start validation, with no arm backend or arm actuator calls."""
from __future__ import annotations

import math
import time

from .config import validate_config
from .confirmation import require_start_confirmation
from .gripper_worker import GripperWorker, _SDKDriver, _cold_status
from .recording import SessionRecorder


class ABInputGate:
    """Require fresh samples and A/B release; Trigger and Grip are ignored."""

    def __init__(self, timeout_ms):
        self.timeout_ns = round(timeout_ms * 1e6)
        self.last_stamp = self.last_change_ns = None
        self.previous_a = self.previous_b = True
        self.armed = False

    def invalidate(self):
        was_armed = self.armed
        self.armed = False
        self.previous_a = self.previous_b = True
        return was_armed

    def tick(self, frame, now_ns):
        stamp = frame.timestamp_ns
        if isinstance(stamp, bool) or not isinstance(stamp, int) or stamp <= 0:
            invalidated = self.invalidate()
            return [], 'invalid_timestamp', invalidated
        first = self.last_stamp is None
        if not first and stamp < self.last_stamp:
            self.last_stamp, self.last_change_ns = stamp, now_ns
            invalidated = self.invalidate()
            return [], 'timestamp_restarted', invalidated
        if not first and stamp == self.last_stamp:
            if now_ns - self.last_change_ns > self.timeout_ns:
                invalidated = self.invalidate()
                return [], 'input_stale', invalidated
            return [], 'awaiting_new_sample', False
        gap = not first and now_ns - self.last_change_ns > self.timeout_ns
        self.last_stamp, self.last_change_ns = stamp, now_ns
        if gap:
            invalidated = self.invalidate()
            return [], 'input_gap', invalidated
        a, b = bool(frame.right_a), bool(frame.right_b)
        if not self.armed:
            if not first and not a and not b:
                self.armed = True
                self.previous_a = self.previous_b = False
                return [], 'input_ready', False
            return [], 'release_ab_for_fresh_input', False
        a_edge, b_edge = a and not self.previous_a, b and not self.previous_b
        self.previous_a, self.previous_b = a, b
        if a and b:
            return [], 'ab_conflict_ignored', False
        return (['A'] if a_edge else ['B'] if b_edge else []), 'input_ready', False


class ABStartupController:
    PHASES = ('POWER_OFF', 'WAIT_INIT_A', 'READY')

    def __init__(self, metadata):
        self.phase = metadata.get('bootstrap_phase')
        if self.phase not in self.PHASES:
            raise RuntimeError('Cold-start worker did not report a valid phase')
        self.state = metadata.get('state')
        self.voltage = metadata.get('tool_voltage_type')
        self.pending_request = None

    def choose(self, button):
        if self.pending_request is not None:
            return None, 'busy_button_ignored'
        if button == 'B' and self.phase != 'READY':
            return None, 'b_ignored_until_initialized'
        if button == 'A' and self.phase != 'READY':
            return 'bootstrap', 'a_requested_initialization'
        if button in ('A', 'B') and self.phase == 'READY':
            return ('open' if button == 'A' else 'close'), 'ab_requested_move'
        return None, 'button_ignored'

    def consume(self, events, counters, recorder):
        failures = []
        for event in events:
            recorder.event(event, event.get('pc_monotonic_ns'))
            name, kind = event['event'], event.get('kind')
            if name == 'gripper_state':
                self.state = event.get('state', self.state)
                self.phase = event.get('bootstrap_phase', self.phase)
                self.voltage = event.get('tool_voltage_type', self.voltage)
            if name == 'gripper_bootstrap_result':
                self.phase = event.get('phase', self.phase)
                self.state = event.get('state', self.state)
                self.voltage = event.get('tool_voltage_type', self.voltage)
                for field, counter in [('supply_write_attempted', 'tool_power_attempts'),
                                       ('supply_write_succeeded', 'tool_power_tx'),
                                       ('jaw_write_attempted', 'gripper_init_open_attempts'),
                                       ('jaw_write_succeeded', 'gripper_init_open_tx')]:
                    if event.get(field):
                        counters[counter] = counters.get(counter, 0) + 1
                if event.get('jaw_write_attempted'):
                    counters['gripper_attempts'] += 1
                if event.get('jaw_write_succeeded'):
                    counters['gripper_tx'] += 1
                if self.phase == 'FAULT':
                    failures.append(event.get('error') or 'bootstrap failed')
            if name == 'gripper_started' and kind in ('move', 'hold'):
                key = 'gripper_attempts' if kind == 'move' else 'gripper_hold_attempts'
                counters[key] = counters.get(key, 0) + 1
            if name == 'gripper_completed' and kind in ('move', 'hold'):
                key = 'gripper_tx' if kind == 'move' else 'gripper_hold_tx'
                counters[key] = counters.get(key, 0) + 1
            if (name in ('gripper_completed', 'gripper_cancelled', 'gripper_fault')
                    and event.get('request_id') == self.pending_request):
                self.pending_request = None
            if name in ('gripper_fault', 'gripper_shutdown_timeout'):
                failures.append(event.get('error') or event.get('reason') or name)
        if failures:
            raise RuntimeError('Gripper worker: ' + '; '.join(failures))
        if self.phase not in self.PHASES:
            raise RuntimeError('Worker reported invalid cold-start phase')


def _display(phase):
    return {'POWER_OFF': '末端0V：按A仅恢复12V，之后松开再按A初始化/打开',
            'WAIT_INIT_A': '等待初始化：按A打开并确认在线，B暂不执行',
            'READY': '夹爪已就绪：A打开，B闭合；机械臂始终禁用'}[phase]


def wait_for_teleop_gripper(worker, metadata, source, recorder, counters, config, *, seconds=None, stop_check=None):
    """Prepare a peripheral using the existing worker before any arm commands.

    The caller has already obtained the live-run confirmation and connected XR.
    This phase has no arm backend reference. Power/open writes require a fresh
    released-then-pressed A; READY returns without any write or extra prompt.
    The same worker and XR connection continue into the live control loop.
    """
    if counters.get('arm_tx', 0) or counters.get('arm_attempts', 0):
        raise PermissionError('Integrated gripper preparation must precede arm commands')
    counters.setdefault('gripper_attempts', 0)
    counters.setdefault('gripper_tx', 0)
    _cold_status(metadata)
    controller = ABStartupController(metadata)
    gate = ABInputGate(config['safety']['xr_timeout_ms'])
    phase = dict(integrated=True, initial_phase=controller.phase, phase=controller.phase,
                 result='waiting', arm_commands_enabled=False,
                 started_monotonic_ns=time.monotonic_ns())
    recorder.metadata['gripper_startup'] = phase
    recorder.event(dict(event='gripper_startup_entered', phase=controller.phase,
                        arm_commands_enabled=False))
    from .hardware import InputUnavailable
    from .operator_stop import OperatorExitRequested

    started = time.monotonic()
    period = 1 / config['control']['rate_hz']
    previous_display = None
    ever_ready = False
    try:
        while True:
            tick = time.monotonic()
            if stop_check is not None and stop_check():
                time.sleep(period)
                continue
            controller.consume(worker.poll(), counters, recorder)
            phase.update(phase=controller.phase, tool_voltage_type=controller.voltage)
            if controller.phase == 'READY' and controller.pending_request is None:
                checked = _cold_status(dict(state=controller.state, tool_voltage_type=controller.voltage))
                if checked['bootstrap_phase'] != 'READY':
                    raise RuntimeError('Gripper READY phase lacks enabled/online/12V evidence')
                phase.update(result='ready', state=controller.state)
                print('夹爪已就绪，进入遥操作；请先松开A/B和右Grip，再按提示对齐、接合。', flush=True)
                return dict(phase)
            if seconds is not None and tick-started >= seconds:
                raise TimeoutError('夹爪准备尚未完成，机械臂运动未开始')
            try:
                frame = source.read()
                now_ns = time.monotonic_ns()
                buttons, status, invalidated = gate.tick(frame, now_ns)
            except InputUnavailable as exc:
                invalidated = gate.invalidate()
                buttons, status = [], f'input_unavailable: {exc}'
            if invalidated:
                worker.cancel_pending(hold=True)
                recorder.event(dict(event='gripper_startup_input_invalidated', reason=status))
            ever_ready |= gate.armed
            if not ever_ready and time.monotonic()-started > config['safety']['startup_timeout_s']:
                raise TimeoutError('等待VR新鲜输入和A/B释放超时，夹爪未初始化，机械臂运动未开始')
            for button in buttons:
                action, reason = controller.choose(button)
                recorder.event(dict(event='gripper_startup_button', button=button, action=action,
                                    reason=reason, phase=controller.phase, arm_commands_enabled=False))
                # This phase admits only initialization A. Normal A/B moves
                # belong to the live loop after readiness and input release.
                if action != 'bootstrap':
                    continue
                deadline = gate.last_change_ns + gate.timeout_ns
                if time.monotonic_ns() >= deadline:
                    raise TimeoutError('夹爪初始化按键在发送前已过期')
                controller.pending_request = worker.submit_bootstrap(deadline_ns=deadline)
            display = (gate.armed, controller.phase, controller.pending_request is not None)
            if display != previous_display:
                if not gate.armed:
                    message = '请先松开A/B，等待新鲜输入。'
                elif controller.pending_request is not None:
                    message = '正在处理初始化，新的按键不排队。'
                elif controller.phase == 'POWER_OFF':
                    message = '末端0V：按A仅恢复12V，之后松开再按A初始化/打开。'
                else:
                    message = '按A初始化/打开夹爪，B暂不执行。'
                print('夹爪准备中，机械臂运动未开放；' + message, flush=True)
                previous_display = display
            time.sleep(max(0, period-(time.monotonic()-tick)))
    except OperatorExitRequested:
        phase['result'] = 'operator_stop_exit'
        raise
    except KeyboardInterrupt:
        phase['result'] = 'operator_stop'
        raise
    except Exception as exc:
        phase.update(result='fault', error=f'{type(exc).__name__}: {exc}')
        raise
    finally:
        phase.update(phase=controller.phase, finished_monotonic_ns=time.monotonic_ns())
        recorder.event(dict(event='gripper_startup_finished', **phase))


def run_gripper_startup(config, *, enable_motion=False, seconds=None):
    validate_config(config, motion=enable_motion)
    if (config['control'].get('gripper_cold_start_test') is not True
            or config['robot'].get('gripper_cold_start') is not True
            or config['control'].get('arm_enabled') is not False):
        raise ValueError('Dedicated cold-start profile with arm_enabled=false is required')
    if seconds is not None and (isinstance(seconds, bool) or not isinstance(seconds, (int, float))
                                or not math.isfinite(seconds) or seconds <= 0):
        raise ValueError('seconds must be finite and positive')
    if enable_motion:
        print('夹爪冷启动专项：仅A/B；没有机械臂运动、对齐或停止指令。', flush=True)
        print('首次A可能恢复12V或实际张开夹爪；请先清空夹爪和开合区域。', flush=True)
        require_start_confirmation('输入 OK 开始仅A/B夹爪验证（大小写均可）: ', '未启用夹爪动作')
    from .hardware import InputUnavailable, XrSource

    source = XrSource()
    worker = reader = recorder = controller = None
    counters = dict(arm_tx=0, arm_attempts=0, stop_tx=0, stop_attempts=0,
                    stop_hold_tx=0, gripper_tx=0, gripper_attempts=0)
    result, failure = 'stopped', None
    gate = ABInputGate(config['safety']['xr_timeout_ms'])
    period = 1 / config['control']['rate_hz']
    try:
        # Record connection failures too: a missing session must not look like
        # a successful preflight or an unattempted cold-start validation.
        recorder = SessionRecorder(config['recording']['root'],
            dict(session_type='gripper_cold_start_ab_only', simulation=False,
                 dry_run=not enable_motion, formal_session=enable_motion,
                 config=config, device_info=None, arm_capability_enabled=False,
                 arm_backend_constructed=False, allowed_buttons=['A', 'B']),
            config['recording']['camera'])
        print(f'记录目录：{recorder.path}', flush=True)
        if enable_motion:
            worker = GripperWorker(config['robot'], motion_enabled=True, command_timeout_s=5.)
            metadata = worker.start()
        else:
            reader = _SDKDriver(config['robot'])
            metadata = reader.connect()
        controller = ABStartupController(metadata)
        recorder.metadata['device_info'] = metadata
        recorder.event(dict(event='gripper_startup_connected', metadata=metadata))
        source.connect()
        print(_display(controller.phase), flush=True)
        started, next_read = time.monotonic(), time.monotonic()
        previous_display = None
        ever_ready = False
        while seconds is None or time.monotonic()-started < seconds:
            tick = time.monotonic()
            if worker is not None:
                controller.consume(worker.poll(), counters, recorder)
            elif tick >= next_read:
                status = reader.read_bootstrap_status()
                controller.state = status['state']
                controller.phase = status['bootstrap_phase']
                controller.voltage = status['tool_voltage_type']
                next_read = tick + .1
            frame = None
            try:
                frame = source.read()
                now_ns = time.monotonic_ns()
                buttons, status, invalidated = gate.tick(frame, now_ns)
            except InputUnavailable as exc:
                invalidated = gate.invalidate()
                buttons, status = [], f'input_unavailable: {exc}'
                now_ns = time.monotonic_ns()
            if invalidated and worker is not None:
                worker.cancel_pending(hold=True)
                recorder.event(dict(event='ab_input_invalidated', reason=status))
            ever_ready |= gate.armed
            if not ever_ready and time.monotonic()-started > config['safety']['startup_timeout_s']:
                raise TimeoutError('等待VR新鲜输入和A/B释放超时，未开始夹爪操作')
            for button in buttons:
                action, reason = controller.choose(button)
                recorder.event(dict(event='ab_button', button=button, action=action, reason=reason,
                                    phase=controller.phase, dry_run=not enable_motion))
                if not enable_motion or action is None:
                    continue
                if time.monotonic_ns()-gate.last_change_ns > gate.timeout_ns:
                    raise TimeoutError('A/B输入在发送前已过期')
                deadline = gate.last_change_ns + gate.timeout_ns
                if action == 'bootstrap':
                    request = worker.submit_bootstrap(deadline_ns=deadline)
                else:
                    position = config['control']['gripper_open' if action == 'open' else 'gripper_close']
                    request = worker.submit(position, deadline_ns=deadline)
                controller.pending_request = request
            display = (gate.armed, controller.phase, controller.pending_request is not None)
            if display != previous_display:
                if not gate.armed:
                    print('等待新鲜VR输入，请先松开A/B。', flush=True)
                elif controller.pending_request is not None:
                    print('夹爪请求处理中，新的A/B按键不排队。', flush=True)
                else:
                    print('A/B输入已就绪；' + _display(controller.phase), flush=True)
                previous_display = display
            recorder.state(dict(pc_monotonic_ns=time.monotonic_ns(),
                state='BUSY' if controller.pending_request is not None else controller.phase,
                input_ready=gate.armed, input_status=status,
                tool_voltage_type=controller.voltage, gripper=controller.state,
                xr=None if frame is None else dict(timestamp_ns=frame.timestamp_ns,
                    a=bool(frame.right_a), b=bool(frame.right_b)),
                demonstration_valid=False, arm_enabled=False, **counters))
            time.sleep(max(0, period-(time.monotonic()-tick)))
        result = 'duration_limit'
    except KeyboardInterrupt:
        result = 'operator_stop'
    except Exception as exc:
        result, failure = 'fault', f'{type(exc).__name__}: {exc}'
        if recorder is not None:
            recorder.event(dict(event='fault', reason=failure))
    finally:
        if worker is not None:
            try:
                events = worker.close(hold=True)
                if controller is not None and recorder is not None:
                    controller.consume(events, counters, recorder)
            except Exception as exc:
                result, failure = 'cleanup_fault', f'{failure or ""}; gripper cleanup: {exc}'
        for resource in (source, reader):
            if resource is not None:
                try:
                    resource.close()
                except Exception as exc:
                    result, failure = 'cleanup_fault', f'{failure or ""}; disconnect: {exc}'
        if recorder is not None:
            recorder.close(result=result, error=failure, arm_capability_enabled=False, **counters)
            print(f'已结束并保存：{recorder.path}；结果={result}；{counters}', flush=True)
    if failure:
        raise RuntimeError(failure)
    return dict(result=result, **counters)
