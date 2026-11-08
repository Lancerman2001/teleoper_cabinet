from __future__ import annotations

from copy import deepcopy
import math
import time
from types import SimpleNamespace

import numpy as np

from .config import validate_config
from .confirmation import require_start_confirmation
from .control import ControlEngine, Decision
from .errors import RearmEvidenceExpired
from .gripper_worker import GripperWorker
from .one_shot import OneShotRun
from .planner import ReachabilityPlanner
from .recording import SessionRecorder
from .stop_monitor import StopMonitor
from .stop_gate import ArmStopGate
from .speedup import StopValidatedPlanner
from .timebase import xr_timing
from .operator_stop import OperatorButtons, OperatorExitRequested, OperatorCommandInterrupted
from .wrist_recovery import WristRecovery, RecoveryButtons
from .haptics import HapticNotifier, J4LimitWarning


class MotionBudgetExpired(RuntimeError):
    """A normal motion deadline, handled as permanent HOLD rather than FAULT."""


class MotionBudget:
    """One live budget per process, beginning at its first accepted Grip."""

    def __init__(self, seconds=10.0, *, enabled=False):
        if type(enabled) is not bool:
            raise ValueError("motion budget enabled must be a boolean")
        if seconds is None:
            if enabled:
                raise ValueError("an enabled motion budget requires a finite positive duration")
            self.seconds = None
        else:
            if (isinstance(seconds, bool) or not isinstance(seconds, (int, float))
                    or not math.isfinite(seconds) or seconds <= 0):
                raise ValueError("motion_budget_s must be finite and positive")
            self.seconds = float(seconds)
        self.enabled = enabled
        self.deadline_ns = None
        self.exhausted = self.stop_pending = self.stop_succeeded = False
        self.pending_events = []

    def start(self, decision, now_ns):
        accepted_motion = (decision.state == 'ACTIVE' and decision.plan is not None and decision.plan.accepted)
        if (self.enabled and self.deadline_ns is None
                and (decision.status == "clutch_reference" or accepted_motion)):
            self.deadline_ns = now_ns + int(self.seconds * 1e9)
            decision.events.append({"event": "motion_budget_started", "seconds": self.seconds,
                                    "deadline_monotonic_ns": self.deadline_ns,
                                    "segment_id": decision.segment_id})

    def expired(self, now_ns):
        return self.exhausted or (self.enabled and self.deadline_ns is not None and now_ns >= self.deadline_ns)

    def expire(self, engine, now_ns):
        if not self.expired(now_ns) or self.exhausted:
            return
        was_active = engine.state == "ACTIVE" or engine.mapper.active
        self.exhausted = self.stop_pending = True
        self.pending_events.append({"event": "motion_budget_exhausted", "seconds": self.seconds,
                                    "deadline_monotonic_ns": self.deadline_ns})
        if was_active:
            self.pending_events.append({"event": "segment_end", "reason": "motion_budget_exhausted",
                                        "segment_id": engine.segment_id})
        engine.mapper.release()
        engine.state = "HOLD"

    def hold(self, engine, events=()):
        engine.mapper.release()
        engine.state = "HOLD"
        result = Decision("HOLD", "motion_budget_exhausted", request_stop=self.stop_pending,
                          events=self.pending_events + list(events), segment_id=engine.segment_id)
        self.pending_events = []
        return result

    def stopped(self):
        self.stop_pending = False
        self.stop_succeeded = True


def read_control_snapshot(robot, *, use_fk=False):
    """Retain rounded controller feedback while controlling from measured-q FK."""
    snapshot = robot.read()
    if use_fk:
        snapshot.controller_pose = snapshot.pose
        snapshot.pose = robot.fk(snapshot.joint_deg).normalized()
    return snapshot


def _released_frame(frame):
    # Continue timestamp/discontinuity monitoring after expiry without letting
    # subsequent Trigger/Grip/A/B input create new control references or targets.
    return SimpleNamespace(timestamp_ns=frame.timestamp_ns, right_pose=frame.right_pose,
                           right_grip=0.0, right_trigger=0.0, right_a=False, right_b=False)


def _stop_wait_frame(frame):
    return SimpleNamespace(timestamp_ns=frame.timestamp_ns, right_pose=frame.right_pose,
                           right_grip=0.0, right_trigger=0.0,
                           right_a=frame.right_a, right_b=frame.right_b)


def record_stop_events(events, recorder, counters):
    errors = []
    for event in events:
        if recorder is not None:
            recorder.event(event, event.get('pc_monotonic_ns'))
        if event['event'] in ('stop_confirmed', 'stop_unconfirmed'):
            counters[event['event']] = counters.get(event['event'], 0) + 1
        if event['event'] == 'stop_unconfirmed':
            errors.append(event.get('error') or event.get('reason'))
    if errors:
        raise RuntimeError('Arm stop not confirmed: ' + '; '.join(str(e) for e in errors))


def execute_stop(stop, counters, recorder=None):
    """Record an SDK stop ACK separately from feedback stability evidence."""
    counters['stop_attempts'] = counters.get('stop_attempts', 0) + 1
    failure = None
    try:
        report = stop()
    except Exception as exc:
        failure = exc
        report = getattr(exc, 'stop_report', None)
    if failure is None or (isinstance(report, dict) and report.get('stop_sdk_returned_ns') is not None):
        counters['stop_tx'] = counters.get('stop_tx', 0) + 1
    if isinstance(report, dict):
        if report.get('hold_attempted'):
            counters['stop_hold_attempts'] = counters.get('stop_hold_attempts', 0) + 1
        if report.get('hold_succeeded'):
            counters['stop_hold_tx'] = counters.get('stop_hold_tx', 0) + 1
        if recorder is not None:
            recorder.event(dict(report, event=('stop_report'
                if report.get('type') == 'stop_without_target' else 'stop_hold_report')))
    if failure is not None:
        raise failure
    return report


def console_status(state, status, *, control_mode='coarse'):
    states = {"WAIT_TRACKING": "等待追踪", "WAIT_ALIGNMENT": "等待对齐", "READY": "就绪",
              "ACTIVE": "遥操作中", "HOLD": "保护保持", "FAULT": "故障"}
    messages = {
        "release_controls_wait_for_fresh_input": "请松开所有按键，等待新鲜输入",
        "press_trigger_to_align": "请松开 Grip，按 Trigger 对齐",
        "aligned_release_trigger_then_grip": "对齐完成，松开 Trigger 后按 Grip 接合",
        "release_grip_then_press_trigger": "请松开 Grip，再按 Trigger 对齐",
        "release_grip_to_retry": "已保持，请松开 Grip 后重新接合",
        "grip_released": "已保持", "clutch_reference": "起点已记录，可以移动",
        "accepted": "目标通过", "backtracked": "已缩小步幅", "at_target": "当前已到目标",
        "awaiting_new_sample": "等待下一帧输入",
        "xr_timestamp_restarted": "数据流已重启，请恢复追踪后重新对齐",
        "xr_timestamp_timeout": "输入停更，请恢复追踪后重新对齐",
        "xr_stream_gap": "输入中断，请恢复追踪后重新对齐",
        "xr_pose_discontinuity": "检测到位姿跳变，请松开 Grip 后重新对齐",
        "ik_no_solution": "逆解未通过，已保持；松开 Grip 后可换方向重试",
        "joint_limit": "接近关节软限位，已停止向限位方向发目标；松开 Grip 后检查姿态",
        "joint_step_limit": "关节变化过大，已保持", "joint_tracking_error": "关节跟随偏差超限",
        "workspace_limit": "目标超出配置空间", "measured_workspace_limit": "当前末端已在配置空间外",
        "position_lead_limit": "位置目标领先过多，已保持", "orientation_lead_limit": "姿态目标领先过多，已保持",
        "invalid_xr_input": "输入暂不可用，请确认手柄跟手后重新对齐",
        "robot_read_exceeded_xr_deadline": "反馈读取过慢，请重新对齐",
        "processing_deadline_exceeded": "计算耗时超过输入期限，请重新对齐",
        "motion_budget_exhausted": "本轮运动时间已用完，已保持并继续记录，请输入结束收尾",
        "speedup_stop_check_required": "先以跟随模式小幅移动并松Grip，通过本轮试停后才能进入精调和高档",
        "gripper_only_mode": "夹爪独立控制：A 打开、B 闭合，机械臂目标已禁用",
        "awaiting_stop_confirmation": "正在确认停稳，暂不重新接合机械臂",
        "release_grip_after_stop": "已确认停稳，请真正松开 Grip 后再接合",
        "fine_ready": "拨杆精调就绪：按住右Grip后拨动摇杆",
        "fine_center_sticks": "请将双杆回中，再拨动所需方向",
        "fine_stick_neutral": "拨杆已回中，保持当前状态",
        "fine_waiting_for_feedback": "等待机械臂反馈跟上，暂不推进目标",
        "fine_feedback_wait_timeout": "机械臂持续未跟上目标，已保持，请松Grip检查",
        "fine_input_unavailable": "拨杆输入不可用，请松开Grip并将双杆回中",
        "awaiting_fresh_stop_proof": "停稳证明已过期，保持并重新采集反馈",
        "operator_controls_wait_release": "停止按键待就绪，请松开所有按键并将双杆回中",
        "operator_stop_locked": "操作者停止已锁定，正在确认停稳；松Trigger不会恢复运动",
        "operator_trigger_stop": "右Trigger停止已锁定，正在确认停稳",
        "operator_stop_input_unavailable": "停止按键输入失效，运动已封锁；恢复输入后重新对齐",
        "operator_stop_release_controls": "停止已锁定，请松开Grip、Trigger、A/B和摇杆按键，双杆回中",
        "operator_stop_press_trigger_to_reset": "停止已确认；按一次右Trigger重新对齐，再松开Trigger并重新按Grip",
        "operator_stop_reset_requested": "正在检查停稳证明和重新对齐条件",
        "operator_stop_exit_requested": "左摇杆按下：请求停止并保存退出",
        "operator_wrist_recovery_cancelled": "腕部回退已停止并锁定，请松开全部控件，停稳后重新按Trigger对齐",
        "operator_wrist_recovery_completed": "腕部回退已完成并停止，停稳后重新按Trigger对齐",
        "operator_wrist_recovery_input_unavailable": "腕部回退输入失效，已停止并锁定",
        "operator_wrist_recovery_start_changed": "腕部回退起始位置已变化，已停止并锁定",
        "operator_wrist_recovery_measured_displacement": "腕部参考点偏移超出实验范围，已停止并锁定",
        "operator_wrist_recovery_timeout": "腕部回退未在时限内完成，已停止并锁定",
        "operator_wrist_recovery_tracking_error": "腕部回退跟踪偏差超限，已停止并锁定",
    }
    if control_mode == 'fine' and status == 'grip_released':
        return f"{states.get(state, state)}：运动许可关闭，请按住右侧Grip握持键（前方Trigger扳机不提供许可）"
    return f"{states.get(state, state)}：{messages.get(status, status)}"


def print_episode_status(recorder):
    status = recorder.episode_status
    if status is None:
        return
    display = tuple(status.get(key) for key in ("state", "mode", "error", "path", "input_ready", "last_result",
                                               "start_confirmation_pending", "start_release_required",
                                               "xr_stream_online", "xr_connection_generation", "pending_rgb_reset"))
    if display == getattr(recorder, "_episode_display", None):
        return
    recorder._episode_display = display
    modes = {"rgb": "RGB彩色", "depth": "原始深度", "rgbd": "RGB＋深度"}
    states = {"IDLE": "待机，未录制", "STARTING": "相机初始化中", "RECORDING": "录制中",
              "SAVING": "保存中", "ERROR": "录制故障", "CLOSED": "已关闭"}
    text = f"采集：{states.get(status.get('state'), status.get('state'))}；模式={modes.get(status.get('mode'), status.get('mode'))}"
    if status.get("state") == "IDLE":
        hold_s = status.get("start_hold_ms", 1000) / 1000
        if status.get("start_release_required"):
            text += f"；已长按满{hold_s:g}秒，请松开左Grip确认开始"
        elif status.get("start_confirmation_pending"):
            text += f"；继续按住左Grip满{hold_s:g}秒，再松开确认开始"
        else:
            text += f"；左X选择模式，左Grip长按{hold_s:g}秒后松开才开始录制"
    if status.get("error"):
        text += f"；错误={status['error']}"
    if status.get("path"):
        text += f"；{'上一段目录' if status.get('state') == 'IDLE' else '目录'}={status['path']}"
    if status.get("last_result"):
        labels = {"completed": "已完整保存", "incomplete": "已保存，但数据不完整", "failed": "保存或采集失败"}
        text += "；上一段=" + labels.get(status["last_result"], status["last_result"])
    if status.get("input_ready") is False or status.get("inputs_ready") is False:
        text += "；等待新鲜输入，请先松开左手按键"
    if status.get("pending_rgb_reset"):
        text += "；保存当前段后恢复RGB"
    elif status.get("xr_stream_online") is True:
        text += f"；VR输入连接代次={status.get('xr_connection_generation')}"
    elif status.get("xr_stream_online") is False:
        text += "；等待VR新鲜输入流"
    print(text, flush=True)


def collect_gripper_events(worker, counters, recorder=None, *, events=None):
    """Count SDK starts/acknowledgements, never treating queue admission as TX."""
    failures = []
    for event in worker.poll() if events is None else events:
        if recorder is not None:
            recorder.event(event, event.get("pc_monotonic_ns"))
        name, kind = event.get("event"), event.get("kind")
        key = None
        if name == "gripper_queued" and kind == "move":
            key = "gripper_queued"
        elif name == "gripper_started":
            key = "gripper_attempts" if kind == "move" else "gripper_hold_attempts"
        elif name == "gripper_completed":
            key = "gripper_tx" if kind == "move" else "gripper_hold_tx"
        elif name == "gripper_cancelled":
            key = "gripper_cancelled" if kind == "move" else "gripper_hold_cancelled"
        elif name in ("gripper_fault", "gripper_shutdown_timeout"):
            failures.append(str(event.get("error") or event.get("reason") or name))
        if key is not None:
            counters[key] = counters.get(key, 0) + 1
    if failures:
        raise RuntimeError("Gripper worker: " + "; ".join(failures))


def record_controller_motion_status_events(robot, recorder):
    if robot is None or recorder is None:
        return
    drain = getattr(robot, "drain_controller_motion_status_events", None)
    if drain is None:
        return
    for event in drain():
        recorder.event(event, event.get("pc_monotonic_ns"))


def attempt_arm_rearm(robot, gate, confirmation, recorder=None):
    """Only expired, otherwise valid evidence is a recoverable wait."""
    resume = getattr(robot, 'resume_arm_motion', None)
    try:
        if resume is not None:
            resume(confirmation)
    except RearmEvidenceExpired as exc:
        gate.defer_rearm()
        if recorder is not None:
            recorder.event({'event': 'arm_rearm_deferred', 'reason': 'evidence_expired',
                'sample_timestamp_ns': exc.sample_timestamp_ns,
                'checked_at_ns': exc.checked_at_ns, 'age_ms': exc.age_ns / 1e6})
        return False
    return True


def dispatch(decision, robot, backend, enable_motion, counters, fresh_check=None, *, arm_enabled=True,
             gripper_worker=None, gripper_deadline_ns=None, stop_monitor=None, recorder=None,
             stop_joint_deg=None, stop_gate=None):
    """The only dispatch point. Dry-run never calls any actuator, including stop."""
    if not enable_motion:
        return

    def require_fresh():
        if fresh_check is not None and not fresh_check():
            raise TimeoutError("XR command deadline expired during actuator dispatch")

    if decision.request_stop:
        monitor_error = None
        if stop_monitor is not None:
            try:
                events = stop_monitor.request(time.monotonic_ns(), stop_joint_deg)
                if decision.status == 'fine_stick_neutral':
                    for event in events:
                        event['rearm_source'] = 'fine_neutral'
                if stop_gate is not None:
                    stop_gate.stop_events(events, arm_attempts=counters.get('arm_attempts', 0))
                record_stop_events(events, recorder, counters)
            except Exception as exc:
                monitor_error = exc
        arm_only = decision.status in ("grip_released", "aligned_release_trigger_then_grip", "fine_stick_neutral")
        operator_stop = decision.status.startswith('operator_')
        if gripper_worker is not None and not arm_only and not operator_stop:
            gripper_worker.cancel_pending(hold=True)
        stop = robot.stop if arm_only or gripper_worker is not None else getattr(robot, "stop_all", robot.stop)
        try:
            report = execute_stop(stop, counters, recorder)
        finally:
            # An operator stop reaches the arm before any potentially slow jaw
            # cancellation. No automatic opening, power-off or arm hold target.
            if operator_stop and gripper_worker is not None:
                gripper_worker.cancel_pending(hold=True)
        if (stop_monitor is not None and isinstance(report, dict)
                and report.get('stop_sdk_returned_ns') is not None):
            events = stop_monitor.acknowledge(report['stop_sdk_returned_ns'])
            if stop_gate is not None:
                stop_gate.stop_events(events, arm_attempts=counters.get('arm_attempts', 0))
            record_stop_events(events, recorder, counters)
        if recorder is not None and stop_monitor is not None:
            recorder.event({'event': 'stop_sdk_returned',
                            'stop_mode': getattr(robot, 'config', {}).get('stop_mode', 'unknown')},
                           None if not isinstance(report, dict) else report.get('stop_sdk_returned_ns'))
        if monitor_error is not None:
            raise monitor_error
        if decision.plan is not None and decision.plan.accepted and recorder is not None:
            recorder.event({'event': 'arm_plan_discarded', 'reason': 'stop_has_priority'})
    # An arm plan from the same decision can never undo the stop, even in a
    # direct/legacy caller that did not construct a feedback monitor.
    if not decision.request_stop and decision.plan is not None and decision.plan.accepted:
        if not arm_enabled:
            raise RuntimeError("Arm target blocked in gripper-only mode")
        if stop_monitor is not None and (stop_monitor.pending or stop_monitor.failure is not None):
            raise RuntimeError('Arm target blocked until stop is confirmed')
        if stop_gate is not None and stop_gate.blocked:
            raise RuntimeError('Arm target blocked until a real fresh Grip release after stop confirmation')
        require_fresh()
        counters["arm_attempts"] = counters.get("arm_attempts", 0) + 1
        command = dict(event="arm_command", command_id=counters["arm_attempts"], backend=backend,
                       joint_deg=decision.plan.joint_deg,
                       pose=None if getattr(decision.plan, "pose", None) is None else decision.plan.pose.as_dict(),
                       segment_id=decision.segment_id, started_ns=time.monotonic_ns(),
                       sdk_acknowledged=False, physical_execution_timestamp_ns=None)
        try:
            if backend == "joint":
                robot.send_joint(decision.plan.joint_deg)
            else:
                robot.send_pose(decision.plan.pose)
        except Exception as exc:
            if recorder is not None:
                recorder.event(dict(command, finished_ns=time.monotonic_ns(), error=str(exc)))
            raise
        counters["arm_tx"] += 1
        if recorder is not None:
            recorder.event(dict(command, finished_ns=time.monotonic_ns(), sdk_acknowledged=True))
        require_fresh()
    if (decision.gripper_position is not None
            and not (decision.request_stop and decision.status.startswith('operator_'))):
        require_fresh()
        if gripper_worker is not None:
            gripper_worker.submit(decision.gripper_position, deadline_ns=gripper_deadline_ns)
        else:
            counters["gripper_attempts"] = counters.get("gripper_attempts", 0) + 1
            started_ns = time.monotonic_ns()
            try:
                robot.set_gripper(decision.gripper_position)
            except Exception as exc:
                if recorder is not None:
                    recorder.event(dict(event="gripper_command", position=decision.gripper_position,
                        started_ns=started_ns, finished_ns=time.monotonic_ns(), sdk_acknowledged=False,
                        error=str(exc)))
                raise
            counters["gripper_tx"] += 1
            if recorder is not None:
                recorder.event(dict(event="gripper_command", position=decision.gripper_position,
                    started_ns=started_ns, finished_ns=time.monotonic_ns(), sdk_acknowledged=True))
        require_fresh()


def record_tick(recorder, decision, snapshot, frame, engine, counters, *, now_ns, mode, simulation=False,
                left_controls=None, robot=None, timing=None):
    record_controller_motion_status_events(robot, recorder)
    for event in decision.events:
        recorder.event(event, now_ns)
    plan = decision.plan
    recorder.state({
        "pc_monotonic_ns": now_ns, "mode": mode, "simulation": simulation,
        "control_timing": timing,
        "state_timestamp_ns": snapshot_recording_timestamp(snapshot),
        "state_timestamp_source": "PC joint/TCP query midpoint estimate; controller sample time unavailable",
        "state": decision.state, "status": decision.status,
        "speedup_stage": getattr(getattr(engine, 'planner', None), 'stage', None),
        "segment_id": decision.segment_id, "alignment_generation": engine.mapper.generation,
        "demonstration_valid": (mode == "motion" and decision.state == "ACTIVE" and plan is not None
            and plan.accepted and getattr(engine, 'control_mode', 'coarse') != 'wrist_recovery'),
        "robot_read_started_ns": snapshot.read_started_ns, "robot_read_finished_ns": snapshot.read_finished_ns,
        "joint_query_started_ns": getattr(snapshot, "joint_read_started_ns", None),
        "joint_query_finished_ns": getattr(snapshot, "joint_read_finished_ns", None),
        "joint_deg": snapshot.joint_deg,
        "actual_pose": getattr(snapshot, "controller_pose", snapshot.pose).as_dict(),
        "control_feedback_pose": snapshot.pose.as_dict(), "gripper": snapshot.gripper,
        "execution_status": getattr(snapshot, "execution_status", None),
        "left_controls": left_controls,
        "control_mode": getattr(engine, 'control_mode', 'coarse'),
        "motion_controls": getattr(engine, 'motion_controls', None),
        "fine_axes": [{'axis': x.axis, 'value': x.value}
                      for x in getattr(engine, 'fine_intents', ())],
        "xr": None if frame is None else {"timestamp_ns": frame.timestamp_ns, "pose_xyzw": frame.right_pose,
                                           "grip": frame.right_grip, "trigger": frame.right_trigger,
                                           "a": frame.right_a, "b": frame.right_b},
        "xr_timing": None if frame is None else xr_timing(frame),
        "requested_pose": None if decision.requested is None else decision.requested.as_dict(),
        "bounded_requested_pose": None if plan is None or getattr(plan, "bounded_requested_pose", None) is None else plan.bounded_requested_pose.as_dict(),
        "intent_limits": [] if plan is None else list(getattr(plan, "intent_limits", ())),
        "command_pose": None if plan is None or plan.pose is None else plan.pose.as_dict(),
        "command_joint_deg": None if plan is None else plan.joint_deg,
        "ik_attempts": None if plan is None else plan.attempts,
        "step_scale": None if plan is None else plan.scale,
        "translation_scale": getattr(plan, "translation_scale", None),
        "rotation_scale": getattr(plan, "rotation_scale", None),
        "gripper_request": decision.gripper_position, **counters,
    })


def snapshot_recording_timestamp(snapshot):
    started = getattr(snapshot, "joint_read_started_ns", None)
    finished = getattr(snapshot, "joint_read_finished_ns", None)
    if started is None or finished is None:
        started, finished = snapshot.read_started_ns, snapshot.read_finished_ns
    return (started + finished) // 2


def run_demo(config, output=None, steps=240, dry_run=False):
    from .simulation import SimulatedRobot, demo_frames

    config = deepcopy(config)
    robot = SimulatedRobot(motion_enabled=not dry_run)
    planner = ReachabilityPlanner(robot.solve_ik, robot.lower_deg, robot.upper_deg,
                                  dict(config["safety"], control_rate_hz=config["control"]["rate_hz"]),
                                  enforce_feedback_lead=not dry_run)
    engine = ControlEngine(config, planner)
    recorder = SessionRecorder(output or config["recording"]["root"],
                               {"simulation": True, "dry_run": dry_run, "config": config,
                                "device_info": robot.connect(), "synthetic_camera": True})
    counters = {"arm_tx": 0, "gripper_tx": 0, "stop_tx": 0}
    base_ns = time.monotonic_ns()
    states = set()
    try:
        for index, frame in demo_frames(config, steps):
            now_ns = base_ns + index * 20_000_000
            robot.force_no_solution = index == 65
            snapshot = robot.read(now_ns)
            decision = engine.tick(frame, snapshot, now_ns)
            dispatch(decision, robot, config["control"]["backend"], not dry_run, counters)
            if index % 4 == 0:
                recorder.synthetic_frame(index // 4, now_ns)
            record_tick(recorder, decision, snapshot, frame, engine, counters,
                        now_ns=now_ns, mode="simulation", simulation=True)
            states.add(decision.state)
        if not dry_run and counters["arm_tx"]:
            counters["stop_attempts"] = counters.get("stop_attempts", 0) + 1
            robot.stop()
            counters["stop_tx"] += 1
        recorder.close(result="completed", states_observed=sorted(states), **counters)
    except BaseException:
        recorder.close(result="failed", **counters)
        raise
    finally:
        robot.close()
    return {"session": str(recorder.path), "simulation": True, "dry_run": dry_run,
            "states_observed": sorted(states), "rows": recorder.row_count, "frames": recorder.frame_count, **counters}


def run_live(config, *, enable_motion=False, seconds=None):
    validate_config(config, motion=enable_motion)
    if config['control'].get('gripper_cold_start_test', False):
        raise ValueError('冷启动A/B配置只允许 gripper-startup-test 专用入口')
    # Imports remain local: help, tests and demo never initialize device SDKs.
    from .hardware import InputUnavailable, RealManBackend, XrSource

    if enable_motion:
        arm_enabled = config["control"].get("arm_enabled", True)
        label = "夹爪独立测试" if not arm_enabled else ("受限方向试动" if config["control"].get("trial_mode", False) else "真实遥操作")
        print(f"{label}：{config['robot']['ip']}；发送后端={config['control']['backend']}。")
        print("先松开 A/B；就绪后 A 打开、B 闭合，无需 Trigger 或 Grip。" if not arm_enabled else "先松开所有按键；就绪后按 Trigger 对齐，再按 Grip 接合。")
        print("本轮夹爪控制：已启用，A/B 独立开合。" if config["control"]["gripper_enabled"] else "本轮夹爪控制：已禁用，A/B 只记录，不执行。")
        if config["control"].get("unlimited_motion_budget", False):
            print("本轮无运动总时长限制；停稳确认上限2秒；每轴目标距控制器限位保留10度，软限位触发后松开Grip检查姿态。")
        require_start_confirmation("输入 OK 开始本次真实遥操作（大小写均可）: ", "未启用运动")
    arm_enabled = config["control"].get("arm_enabled", True)
    stop_timeout_s = float(config["safety"].get("stop_confirmation_timeout_s", 1.0))
    robot = RealManBackend(config["robot"], motion_enabled=enable_motion,
                           stop_confirmation_timeout_s=stop_timeout_s)
    source = XrSource()
    recorder = None
    gripper_worker = None
    gripper_worker_started = False
    haptic_notifier = None
    # Every live arm path uses the same feedback stop/rearm contract. A legacy
    # verify_grip_stop=false flag cannot silently bypass the backend stop latch.
    stop_monitor = StopMonitor(timeout_s=stop_timeout_s) if enable_motion and arm_enabled else None
    fine_options = config['control'].get('fine', {})
    fine_enabled = fine_options.get('enabled', False)
    stop_gate = ArmStopGate(config['control']['grip_threshold'],
        fine_deadzone=fine_options.get('deadzone', .15),
        input_timeout_ms=config['safety']['xr_timeout_ms']) if stop_monitor is not None else None
    one_shot = OneShotRun(config) if enable_motion and config['control'].get('one_shot_free_workspace', False) else None
    counters = {"arm_tx": 0, "gripper_tx": 0, "stop_tx": 0}
    result, failure = "stopped", None
    period = 1 / config["control"]["rate_hz"]
    unlimited_budget = config["control"].get("unlimited_motion_budget", False)
    budget = MotionBudget(None if unlimited_budget else config["control"].get("motion_budget_s", 10.0),
                         enabled=enable_motion and not unlimited_budget)
    operator_buttons = OperatorButtons(config) if config['control'].get('operator_stop_buttons', False) else None
    try:
        one_shot_metadata = None if one_shot is None else one_shot.claim()
        metadata = robot.connect()
        metadata["control_pose_source"] = "fk_measured_joints_controller_dh" if enable_motion else "controller_feedback"
        snapshot = read_control_snapshot(robot, use_fk=enable_motion)
        work, tool = metadata.get("active_work_frame", {}), metadata.get("active_tool_frame", {})
        print(f"工作坐标：{work.get('name', 'unknown')}；工具坐标：{tool.get('name', 'unknown')}")
        if metadata.get("fk_check", {}).get("passed") is False:
            print(f"FK 核对尚未通过，本轮只读预览结果须检查：{metadata['fk_check']}")
        if enable_motion and arm_enabled:
            for i, axis in enumerate("xyz"):
                bounds = config["safety"]["workspace"][axis]
                if ((bounds['min'] is not None and snapshot.pose.position[i] < bounds['min'])
                        or (bounds['max'] is not None and snapshot.pose.position[i] > bounds['max'])):
                    raise RuntimeError("当前 TCP 已在配置空间外，请重新执行只读 prepare 并核对现场")
        planner = ReachabilityPlanner(robot.solve_ik, robot.lower_deg, robot.upper_deg,
                                      dict(config["safety"], control_rate_hz=config["control"]["rate_hz"]),
                                      enforce_feedback_lead=enable_motion)
        joint_limit_margin_deg = planner.joint_limit_margin_deg
        speed_experiment = config['control'].get('speed_experiment', False)
        speedup = StopValidatedPlanner(planner, strict_stop=speed_experiment) if (
            enable_motion and (config['control'].get('one_shot_speedup_trial', False)
                               or speed_experiment)) else None
        if fine_enabled:
            from .mode_control import ModeControlEngine, refreshed_motion_controls
            engine = ModeControlEngine(config, planner, robot.fk, work_frame=work)
            # Fine planning shares the base command state. Coarse planning goes
            # through the low-speed gate; fine mode stays blocked until unlock.
            if speedup is not None:
                engine.planner = speedup
                engine.speed_gate = speedup
        else:
            engine = ControlEngine(config, speedup if speedup is not None else planner)
        if speedup is not None:
            planner = speedup
        wrist_options = config['control'].get('wrist_recovery', {})
        wrist = WristRecovery(planner, robot.fk, wrist_options) if wrist_options.get('enabled', False) else None
        wrist_buttons = RecoveryButtons(config['control']['grip_threshold'],
            fine_options.get('deadzone', .15),config['alignment']['trigger_off']) if wrist is not None else None
        base_planner = getattr(planner, 'planner', planner)
        limit_warning = J4LimitWarning(base_planner.command_lower[3], base_planner.command_upper[3],
            wrist_options.get('warning_margin_deg', 12.)) if operator_buttons is not None else None
        recorder = SessionRecorder(config["recording"]["root"],
                                   {"simulation": False, "dry_run": not enable_motion, "config": config,
                                    "device_info": metadata, "feedback_lead_protection": enable_motion,
                                    "gripper_execution": "independent_process" if enable_motion and config["control"]["gripper_enabled"] else "disabled",
                                    "one_shot": one_shot_metadata,
                                    "verify_grip_stop": stop_monitor is not None,
                                    "speedup_requires_observed_grip_stop": speedup is not None,
                                    "speed_experiment": bool(speed_experiment),
                                    "motion_budget_s": budget.seconds if enable_motion else None,
                                    "motion_budget_unlimited": bool(enable_motion and unlimited_budget),
                                    "joint_limit_margin_deg": joint_limit_margin_deg}, config["recording"]["camera"],
                                   episode_config=config["recording"].get("episodes"),
                                   telemetry_config=config["recording"].get("telemetry"))
        recorder.start_camera()
        haptic_notifier = HapticNotifier(config['control'].get('haptics', {}))
        if enable_motion:
            haptic_notifier.start()
        if operator_buttons is not None:
            recorder.event(dict(event='haptic_configuration', enabled=haptic_notifier.enabled,
                physical_vibration_confirmed=False, receiver_required=True))
            if not haptic_notifier.enabled:
                print('震动未启用：需安装头显接收代码并完成联调；当前保留终端限位提示。', flush=True)
        if enable_motion and config["control"]["gripper_enabled"]:
            gripper_config = dict(config["robot"])
            if config['control'].get('gripper_startup_in_teleop', False):
                gripper_config['gripper_cold_start'] = True
            gripper_worker = GripperWorker(gripper_config, motion_enabled=True)
            gripper_metadata = gripper_worker.start()
            gripper_worker_started = True
            recorder.event({"event": "gripper_worker_ready", "metadata": gripper_metadata})
        source.connect()
        print(f"记录目录：{recorder.path}")
        print("模式：真实运动" if enable_motion else "模式：只读干运行，arm_tx=0 / gripper_tx=0")
        if speed_experiment and enable_motion:
            print('启动试停：先以20mm/s、6°/s在10mm／1°目标范围内试动并松Grip。'
                  '停稳须≤1秒且反馈漂移≤1°，未通过则本轮结束；通过并真实松Grip后解锁高档。', flush=True)
        started = last_print = time.monotonic()
        camera_started_ns = time.monotonic_ns()
        ever_ready = False
        previous_display = None
        gripper_inputs_valid = False
        operator_display = None
        if operator_buttons is not None:
            print('停止键：运动中右Trigger锁定停止；左摇杆按下停止并保存退出。停止复位需松开全部控件并另按Trigger对齐。', flush=True)

        def observe_stop(snapshot):
            if limit_warning is not None:
                warning = limit_warning.update(snapshot.joint_deg[3], time.monotonic_ns())
                if warning is not None:
                    recorder.event(warning)
                    print(f"J4接近软件限位：当前{warning['j4_deg']:.2f}°，剩余{warning['remaining_deg']:.2f}°。", flush=True)
                    haptic_notifier.notify(strong=warning['remaining_deg'] <= 3.)
                for event in haptic_notifier.events():
                    recorder.event(event)
            if stop_monitor is None:
                return
            events = stop_monitor.observe(snapshot.joint_deg, time.monotonic_ns(),
                sample_timestamp_ns=snapshot.read_finished_ns)
            stop_gate.stop_events(events, arm_attempts=counters.get('arm_attempts', 0))
            record_stop_events(events, recorder, counters)
            refresh = stop_gate.refresh_feedback(snapshot.joint_deg, time.monotonic_ns(),
                sample_timestamp_ns=snapshot.read_finished_ns)
            for event in refresh:
                recorder.event(event, event.get('pc_monotonic_ns'))
            if stop_gate.failure is not None:
                raise RuntimeError('Arm rearm stability not confirmed: ' + str(stop_gate.failure))
            if speedup is not None:
                for event in speedup.stop_events(events):
                    recorder.event(event)
                    if event['event'] == 'speedup_stop_check_failed':
                        raise RuntimeError('Speed experiment stop check failed: ' + event['reason']
                            + '; elapsed_ms=' + str(event['stop_elapsed_ms'])
                            + '; joint_drift_deg=' + str(event['max_joint_drift_deg']))
                    print('小幅松Grip停止检查已通过；松开后再次按Grip进入提速档。', flush=True)

        def commit_operator_stop():
            pending_events = [(event, event.get('pc_monotonic_ns')) for event in operator_buttons.events()]
            if operator_buttons.take_stop_request():
                if wrist_buttons is not None:
                    if wrist_buttons.phase != 'idle':
                        pending_events.append((dict(event='wrist_recovery_cancelled', reason=operator_buttons.reason),None))
                    wrist_buttons.cancel()
                invalidated = engine.invalidate(operator_buttons.reason)
                for event in invalidated.events:
                    pending_events.append((event,event.get('pc_monotonic_ns')))
                # Logging errors must never prevent or delay the controller
                # stop. Buffer its few events in memory until the stop returns.
                stop_log = SimpleNamespace(event=lambda event, stamp=None:pending_events.append((event,stamp)))
                stop_failure = None
                try:
                    dispatch(Decision('HOLD', operator_buttons.reason, request_stop=True), robot,
                        config['control']['backend'], enable_motion, counters, arm_enabled=arm_enabled,
                        gripper_worker=gripper_worker, stop_monitor=stop_monitor, stop_gate=stop_gate,
                        recorder=stop_log, stop_joint_deg=snapshot.joint_deg)
                except Exception as exc:
                    stop_failure = exc
                for event, stamp in pending_events:
                    try:recorder.event(event,stamp)
                    except Exception as exc:
                        if stop_failure is None:stop_failure=exc
                if stop_failure is not None:raise stop_failure
                haptic_notifier.notify(strong=True)
            else:
                for event, stamp in pending_events:recorder.event(event,stamp)
            if operator_buttons.exit_requested:
                print('左摇杆停止退出：已封锁新目标，正在完成停稳确认和数据保存。', flush=True)
                raise OperatorExitRequested()

        def poll_wrist_recovery(sample):
            nonlocal snapshot
            if wrist_buttons is None:
                return False
            eligible = (enable_motion and arm_enabled and operator_buttons.trigger_stop_verified
                and not budget.expired(time.monotonic_ns()) and engine.state != 'ACTIVE'
                and (stop_gate is None or not stop_gate.blocked)
                and (speedup is None or speedup.stage == 'faster'))
            action = wrist_buttons.tick(sample, eligible=eligible)
            if action == 'rejected':
                recorder.event(dict(event='wrist_recovery_request_rejected',
                    reason='release_controls_and_complete_grip_stop_and_trigger_stop_checks'))
                print('J4回退未开放：先通过本轮松Grip试停及右Trigger停止/重新对齐，再松Grip、双杆回中后按右摇杆。', flush=True)
            if action == 'prepare':
                snapshot = read_control_snapshot(robot, use_fk=enable_motion)
                path = wrist.prepare(snapshot.joint_deg)
                if path is None:
                    recorder.event(dict(event='wrist_recovery_request_rejected', reason=wrist.status))
                    print('J4回退未启动：'+wrist.status+'；机械臂保持原状态。', flush=True)
                    return False
                engine.invalidate('wrist_recovery_requested')
                engine.control_mode = 'wrist_recovery'
                wrist_buttons.arm()
                recorder.event(dict(event='wrist_recovery_armed', start_joint_deg=path.start,
                    target_joint_deg=path.target, duration_s=path.duration_s,
                    reference_point='configured_tool_origin_not_calibrated_grasp_point',
                    predicted_reference_displacement_m=path.max_reference_displacement_m,
                    predicted_orientation_change_deg=path.max_orientation_change_deg))
                print('J4小步回退已准备：松开右摇杆按键和Grip，再按住Grip执行；松Grip或按Trigger即停止。', flush=True)
                record_tick(recorder,Decision('READY','wrist_recovery_armed',segment_id=engine.segment_id),
                    snapshot,None,engine,counters,now_ns=time.monotonic_ns(),mode='motion',robot=robot)
                return True
            if wrist_buttons.phase == 'idle':
                return False
            if action == 'stop' or budget.expired(time.monotonic_ns()):
                operator_buttons.request_stop('operator_wrist_recovery_cancelled', time.monotonic_ns())
                commit_operator_stop()
                return True
            snapshot = read_control_snapshot(robot, use_fk=enable_motion)
            observe_stop(snapshot)
            try:
                frame = source.read()
            except InputUnavailable:
                operator_buttons.request_stop('operator_wrist_recovery_input_unavailable',time.monotonic_ns())
                commit_operator_stop()
                return True
            if wrist_buttons.phase == 'armed' or action == 'start':
                if np.max(np.abs(snapshot.joint_deg-wrist.path.start)) > .1:
                    operator_buttons.request_stop('operator_wrist_recovery_start_changed',time.monotonic_ns())
                    commit_operator_stop()
                    return True
                if wrist_buttons.phase == 'armed':
                    left=source.read_left_controls() if recorder.episodes is not None else None
                    record_tick(recorder,Decision('READY','wrist_recovery_armed',segment_id=engine.segment_id),
                        snapshot,frame,engine,counters,now_ns=time.monotonic_ns(),mode='motion',
                        left_controls=left,robot=robot)
                    return True
            if action == 'start':
                engine.segment_id += 1
                recorder.event(dict(event='segment_start',segment_id=engine.segment_id,control_mode='wrist_recovery'))
            engine.state = 'ACTIVE'
            if wrist.complete(snapshot.joint_deg):
                operator_buttons.request_stop('operator_wrist_recovery_completed',time.monotonic_ns())
                commit_operator_stop()
                print('J4小步回退完成，已请求停止；停稳后重新按Trigger对齐。',flush=True)
                return True
            plan = wrist.tick(snapshot.joint_deg,time.monotonic_ns(),period)
            if not plan.accepted:
                operator_buttons.request_stop('operator_'+plan.status,time.monotonic_ns())
                commit_operator_stop()
                return True
            decision = Decision('ACTIVE',plan.status,plan=plan,segment_id=engine.segment_id)
            budget.start(decision,time.monotonic_ns())
            def wrist_fresh():
                try:latest=source.read_operator_controls()
                except Exception:latest=dict(valid=False)
                operator_buttons.observe(latest,time.monotonic_ns(),moving=True)
                if (not operator_buttons.blocked and (not wrist_buttons.permitted(latest)
                        or budget.expired(time.monotonic_ns()))):
                    operator_buttons.request_stop('operator_wrist_recovery_cancelled',time.monotonic_ns())
                if operator_buttons.blocked:raise OperatorCommandInterrupted()
                return True
            try:
                dispatch(decision,robot,config['control']['backend'],enable_motion,counters,
                    fresh_check=wrist_fresh,arm_enabled=arm_enabled,gripper_worker=gripper_worker,
                    stop_monitor=stop_monitor,stop_gate=stop_gate,recorder=recorder,
                    stop_joint_deg=snapshot.joint_deg)
            except OperatorCommandInterrupted:
                commit_operator_stop()
                return True
            left=source.read_left_controls() if recorder.episodes is not None else None
            record_tick(recorder,decision,snapshot,frame,engine,counters,now_ns=time.monotonic_ns(),
                mode='motion',left_controls=left,robot=robot)
            return True

        def poll_operator_buttons():
            """Highest-priority raw-button path, independent of pose tracking.

            Called before IO, after IO and immediately before actuator writes.
            A latched stop bypasses normal engines and their automatic rearm.
            """
            nonlocal snapshot, operator_display
            if operator_buttons is None:
                return False
            budget.expire(engine, time.monotonic_ns())
            try:
                sample = source.read_operator_controls()
            except Exception as exc:
                sample = dict(valid=False, error=f'{type(exc).__name__}: {exc}')
            stopped = (stop_gate is None or stop_gate.confirmation is not None
                       and stop_gate.failure is None and stop_monitor is not None and not stop_monitor.pending)
            operator_buttons.observe(sample, time.monotonic_ns(),
                moving=engine.state == 'ACTIVE' or engine.mapper.active
                    or wrist_buttons is not None and wrist_buttons.phase != 'idle',
                stopping=stop_gate is not None and stop_gate.blocked, stopped=stopped and not budget.exhausted)
            commit_operator_stop()
            if not operator_buttons.blocked:
                return poll_wrist_recovery(sample)
            if (not operator_buttons.ever_valid
                    and time.monotonic()-started > config['safety']['startup_timeout_s']):
                raise RuntimeError('停止按键接口未提供有效输入，拒绝开放运动：' + str(sample.get('error', 'no fresh input')))
            # Only read feedback while locked; no planner or A/B requests run.
            snapshot = read_control_snapshot(robot, use_fk=enable_motion)
            observe_stop(snapshot)
            frame = None
            try:
                frame = source.read()
            except InputUnavailable:
                pass
            decision = Decision('HOLD', operator_buttons.status, segment_id=engine.segment_id)
            if stop_gate is not None and frame is not None:
                confirmation = stop_gate.observe_real_frame(frame, time.monotonic_ns(),
                    valid=operator_buttons.reset_requested and not budget.exhausted,
                    now_ns=time.monotonic_ns())
            else:
                confirmation = None
            reset_frame_valid = (frame is not None
                and frame.right_trigger >= config['alignment']['trigger_on']
                and frame.right_grip < config['control']['grip_threshold']
                and not frame.right_a and not frame.right_b)
            reset = (operator_buttons.reset_requested and reset_frame_valid
                     and not budget.exhausted and (stop_gate is None or confirmation is not None
                     and attempt_arm_rearm(robot, stop_gate, confirmation, recorder)))
            if reset:
                # A new alignment, never a continuation of a pre-stop target.
                engine.invalidate('operator_stop_reset')
                if hasattr(engine, 'control_mode'):
                    engine.control_mode = 'coarse'
                if fine_enabled:
                    engine.set_stop_blocked(False)
                engine.inputs_armed = True
                engine.trigger_down = False
                engine.last_stamp = engine.last_change_ns = None
                decision = engine.tick(frame, snapshot, time.monotonic_ns())
                if decision.status != 'aligned_release_trigger_then_grip':
                    raise RuntimeError('Operator stop reset did not establish a new alignment')
                operator_buttons.complete_reset(time.monotonic_ns())
                for event in operator_buttons.events():
                    recorder.event(event)
            left = source.read_left_controls() if recorder.episodes is not None else None
            record_tick(recorder, decision, snapshot, frame, engine, counters,
                now_ns=time.monotonic_ns(), mode='motion' if enable_motion else 'dry_run',
                left_controls=left, robot=robot)
            print_episode_status(recorder)
            if decision.status != operator_display:
                print(console_status(decision.state, decision.status), flush=True)
                operator_display = decision.status
            return True

        if (enable_motion and gripper_worker is not None
                and config['control'].get('gripper_startup_in_teleop', False)):
            from .gripper_startup import wait_for_teleop_gripper
            wait_for_teleop_gripper(gripper_worker, gripper_metadata, source, recorder, counters,
                config, seconds=seconds, **({'stop_check': poll_operator_buttons} if operator_buttons is not None else {}))
            snapshot = read_control_snapshot(robot, use_fk=True)
            planner.reset(snapshot.pose, snapshot.joint_deg)
            engine.invalidate('gripper_startup_complete')
            started = last_print = time.monotonic()
            camera_started_ns = time.monotonic_ns()

        while seconds is None or time.monotonic() - started < seconds:
            tick_start = time.monotonic()
            if poll_operator_buttons():
                time.sleep(period)
                continue
            timing = {"loop_started_ns": time.monotonic_ns()}
            if gripper_worker is not None:
                collect_gripper_events(gripper_worker, counters, recorder)
            frame = None
            input_read_ns = None
            budget.expire(engine, time.monotonic_ns())
            early_events = []
            if budget.stop_pending:
                # A deadline already reached between ticks must stop before
                # another potentially blocking input/feedback read.
                early_hold = budget.hold(engine)
                dispatch(early_hold, robot, config["control"]["backend"], enable_motion, counters,
                         gripper_worker=gripper_worker, stop_monitor=stop_monitor, stop_gate=stop_gate, recorder=recorder,
                         stop_joint_deg=snapshot.joint_deg)
                budget.stopped()
                early_events = early_hold.events
            if recorder.camera_error:
                raise RuntimeError(recorder.camera_error)
            if recorder.telemetry_error:
                raise RuntimeError("遥操作状态记录失败：" + recorder.telemetry_error)
            if config["recording"]["camera"]["enabled"]:
                image = recorder.latest_frame
                camera_age_ns = time.monotonic_ns() - (camera_started_ns if image is None else image["timestamp_ns"])
                camera_timeout_ns = int(max(1.0, 3.0 / config["recording"]["camera"]["fps"]) * 1e9)
                if camera_age_ns > camera_timeout_ns:
                    raise TimeoutError("相机未提供新图像，停止本轮采集/遥操作")
            try:
                frame = source.read()
                if fine_enabled:
                    engine.set_motion_controls(source.read_motion_controls())
                input_read_ns = time.monotonic_ns()
            except InputUnavailable as exc:
                decision = engine.invalidate(f"input_unavailable: {exc}")
                if stop_monitor is not None and decision.request_stop:
                    dispatch(decision, robot, config['control']['backend'], enable_motion, counters,
                             gripper_worker=gripper_worker, stop_monitor=stop_monitor, stop_gate=stop_gate,
                             recorder=recorder, stop_joint_deg=snapshot.joint_deg)
                    decision.request_stop = False
                snapshot = read_control_snapshot(robot, use_fk=enable_motion)
                observe_stop(snapshot)
            else:
                early_grip_stop = False
                if (stop_monitor is not None and engine.state == 'ACTIVE'
                        and frame.right_grip < config['control']['grip_threshold']):
                    # Do not put a blocking robot feedback read in front of a
                    # freshly observed deadman release.
                    recorder.event({'event': 'grip_release_observed',
                                    'xr_timestamp_ns': frame.timestamp_ns,
                                    'previous_feedback_pose': snapshot.pose.as_dict(),
                                    'previous_feedback_joint_deg': snapshot.joint_deg}, input_read_ns)
                    dispatch(Decision('READY', 'grip_released', request_stop=True), robot,
                             config['control']['backend'], enable_motion, counters,
                             gripper_worker=gripper_worker, stop_monitor=stop_monitor, stop_gate=stop_gate,
                             recorder=recorder, stop_joint_deg=snapshot.joint_deg)
                    if speedup is not None:
                        speedup.grip_stop_requested(stop_monitor.requested_ns)
                    early_grip_stop = True
                snapshot = read_control_snapshot(robot, use_fk=enable_motion)
                observe_stop(snapshot)
                budget.expire(engine, time.monotonic_ns())
                if poll_operator_buttons():
                    time.sleep(period)
                    continue
                if time.monotonic_ns() - input_read_ns > engine.timeout_ns:
                    decision = engine.invalidate("robot_read_exceeded_xr_deadline")
                else:
                    refresh = getattr(source, "refresh", None)
                    if (config["control"].get("refresh_input_after_feedback", False)
                            and refresh is not None and not early_grip_stop
                            and engine.can_refresh_input(frame)):
                        refresh_started_ns = time.monotonic_ns()
                        try:
                            frame = refresh(frame, grip_threshold=config["control"]["grip_threshold"])
                            if fine_enabled:
                                engine.set_motion_controls(refreshed_motion_controls(
                                    engine.motion_controls, source.read_motion_controls()))
                            input_read_ns = time.monotonic_ns()
                            if input_read_ns - refresh_started_ns > engine.timeout_ns:
                                raise InputUnavailable("input refresh exceeded deadline")
                        except InputUnavailable as exc:
                            frame = None
                            decision = engine.invalidate(f"input_unavailable: {exc}")
                    if frame is not None:
                        if fine_enabled:
                            engine.set_stop_blocked(budget.exhausted or (stop_gate is not None and stop_gate.blocked))
                        control_frame = _released_frame(frame) if budget.exhausted else (
                            _stop_wait_frame(frame) if speedup is not None and speedup.must_release_grip else (
                            _stop_wait_frame(frame) if stop_gate is not None and stop_gate.blocked
                            and not engine.hold_latched and not fine_enabled else frame))
                        decision = engine.tick(control_frame, snapshot, input_read_ns)
                        ever_ready |= engine.inputs_armed
                        if early_grip_stop and decision.status == 'grip_released':
                            decision.request_stop = False
                        if stop_monitor is not None and stop_monitor.pending and not budget.exhausted:
                            decision.status = 'awaiting_stop_confirmation'
                if stop_gate is not None and frame is not None:
                    confirmation = stop_gate.observe_real_frame(frame, input_read_ns,
                        valid=(engine.inputs_armed and not budget.exhausted
                               and engine.fresh_for_command(time.monotonic_ns())),
                        motion_controls=getattr(engine, 'motion_controls', None),
                        now_ns=time.monotonic_ns())
                    if confirmation is not None:
                        # This clears only a local SDK write latch. Re-engaging
                        # on a subsequent real Grip press creates a new reference.
                        if attempt_arm_rearm(robot, stop_gate, confirmation, recorder):
                            recorder.event({'event': 'arm_rearm_authorized',
                                'requested_monotonic_ns': confirmation['requested_monotonic_ns'],
                                'stop_confirmed_monotonic_ns': confirmation['pc_monotonic_ns'],
                                'real_release_observed_ns': input_read_ns,
                                'xr_timestamp_ns': frame.timestamp_ns,
                                'rearm_source': stop_gate.rearm_source,
                                'actual_grip': frame.right_grip})
                        else:
                            decision.status = 'awaiting_fresh_stop_proof'
                    elif (stop_gate.blocked and stop_gate.confirmation is not None
                          and not budget.exhausted and not engine.hold_latched):
                        decision.status = ('fine_center_sticks' if stop_gate.rearm_source == 'fine_neutral'
                                           else 'release_grip_after_stop')
                if (speedup is not None and frame is not None and not budget.exhausted
                        and (stop_gate is None or not stop_gate.blocked)):
                    for event in speedup.observe_grip(frame.right_grip < config['control']['grip_threshold']):
                        recorder.event(event)
                        if speed_experiment:
                            print('高档已解锁；可继续跟随，或松Grip、摇杆回中后按左Y进入精调。', flush=True)
            budget.start(decision, time.monotonic_ns())
            timing["input_read_completed_ns"] = input_read_ns if frame is not None else None
            timing["decision_finished_ns"] = time.monotonic_ns()
            budget.expire(engine, time.monotonic_ns())
            if budget.exhausted:
                decision = budget.hold(engine, early_events + decision.events)
            if not ever_ready and time.monotonic() - started > config["safety"]["startup_timeout_s"]:
                raise TimeoutError("等待 VR 新鲜输入/按键释放超时；尚未开始遥操作")
            if (decision.plan is not None and decision.plan.accepted or decision.gripper_position is not None):
                if not engine.fresh_for_command(time.monotonic_ns()):
                    decision = engine.invalidate("processing_deadline_exceeded")
            inputs_valid = engine.inputs_armed and not budget.exhausted and decision.state != "HOLD"
            # Tracking loss must cancel a gripper even in gripper-only mode,
            # where no active arm segment exists to set request_stop.
            if gripper_worker is not None and gripper_inputs_valid and not inputs_valid and not decision.request_stop:
                gripper_worker.cancel_pending(hold=True)
            gripper_inputs_valid = inputs_valid
            if enable_motion and (decision.plan is not None and decision.plan.accepted or decision.gripper_position is not None):
                recorder.event({"event": "command_attempt", "state": decision.state,
                                "joint_deg": None if decision.plan is None else decision.plan.joint_deg,
                                "pose": None if decision.plan is None else decision.plan.pose.as_dict(),
                                "gripper_position": decision.gripper_position})
            def command_fresh():
                now_ns = time.monotonic_ns()
                if budget.expired(now_ns):
                    raise MotionBudgetExpired()
                if operator_buttons is not None:
                    try:
                        sample = source.read_operator_controls()
                    except Exception:
                        sample = dict(valid=False)
                    operator_buttons.observe(sample, time.monotonic_ns(),
                        moving=engine.state == 'ACTIVE' or engine.mapper.active,
                        stopping=stop_gate is not None and stop_gate.blocked)
                    if operator_buttons.blocked:
                        raise OperatorCommandInterrupted()
                return engine.fresh_for_command(now_ns)

            try:
                timing["dispatch_started_ns"] = time.monotonic_ns()
                if gripper_worker is not None and decision.gripper_position is not None:
                    # This is a discrete A/B edge already accepted from a fresh
                    # XR sample. Let it wait for an in-flight gripper SDK call;
                    # tracking loss still invalidates the worker epoch below,
                    # so an old queued press cannot fire after reconnect.
                    gripper_deadline_ns = time.monotonic_ns() + int(
                        gripper_worker.command_timeout_s * 1e9)
                else:
                    gripper_deadline_ns = (None if engine.last_change_ns is None
                                           else engine.last_change_ns + engine.timeout_ns)
                if gripper_deadline_ns is not None and budget.deadline_ns is not None:
                    gripper_deadline_ns = min(gripper_deadline_ns, budget.deadline_ns)
                dispatch(decision, robot, config["control"]["backend"], enable_motion, counters,
                         fresh_check=command_fresh, arm_enabled=arm_enabled,
                         gripper_worker=gripper_worker, gripper_deadline_ns=gripper_deadline_ns,
                         stop_monitor=stop_monitor, stop_gate=stop_gate, recorder=recorder, stop_joint_deg=snapshot.joint_deg)
                if speedup is not None:
                    speedup.target_sent(decision)
            except OperatorCommandInterrupted:
                poll_operator_buttons()
                decision = Decision('HOLD', operator_buttons.status, segment_id=engine.segment_id)
            except MotionBudgetExpired:
                budget.expire(engine, time.monotonic_ns())
                decision = budget.hold(engine, decision.events)
                dispatch(decision, robot, config["control"]["backend"], enable_motion, counters,
                         gripper_worker=gripper_worker, stop_monitor=stop_monitor, stop_gate=stop_gate, recorder=recorder,
                         stop_joint_deg=snapshot.joint_deg)
            timing["dispatch_finished_ns"] = time.monotonic_ns()
            if budget.exhausted and decision.request_stop:
                budget.stopped()
            if gripper_worker is not None:
                collect_gripper_events(gripper_worker, counters, recorder)
            left_controls = None
            if recorder.episodes is not None:
                try:
                    left_controls = source.read_left_controls()
                except Exception as exc:
                    left_controls = {"valid": False, "error": str(exc), "pc_read_ns": time.monotonic_ns()}
            record_tick(recorder, decision, snapshot, frame, engine, counters,
                        now_ns=time.monotonic_ns(), mode="motion" if enable_motion else "dry_run",
                        left_controls=left_controls, robot=robot, timing=timing)
            print_episode_status(recorder)
            intent_limits = () if decision.plan is None else getattr(decision.plan, "intent_limits", ())
            display = (decision.state, decision.status, tuple(intent_limits))
            if display != previous_display or time.monotonic() - last_print >= 1:
                labels = {"workspace": "空间边界", "position_lead": "位置前导", "orientation_lead": "转腕前导"}
                limit_text = "；目标限幅（" + "/".join(labels.get(key, key) for key in intent_limits) + "）" if intent_limits else ""
                if intent_limits and decision.plan is not None and decision.plan.accepted:
                    limit_text += "，继续跟随"
                control_label = '精调' if getattr(engine, 'control_mode', 'coarse') == 'fine' else '跟随'
                control_mode = getattr(engine, 'control_mode', 'coarse')
                fine_axes = '/'.join(x.axis for x in getattr(engine, 'fine_intents', ()))
                axis_text = f'；通道={fine_axes}' if fine_axes else ''
                permission_text = ''
                if control_mode == 'fine' and frame is not None:
                    permitted = frame.right_grip >= config['control']['grip_threshold']
                    permission_text = f"；右Grip={frame.right_grip:.2f}（阈值{config['control']['grip_threshold']:.2f}，许可{'开' if permitted else '关'}）"
                print(f"[{control_label}] {console_status(decision.state, decision.status, control_mode=control_mode)}{limit_text}{axis_text}{permission_text}；arm_tx={counters['arm_tx']} gripper_tx={counters['gripper_tx']}", flush=True)
                previous_display, last_print = display, time.monotonic()
            time.sleep(max(0, period - (time.monotonic() - tick_start)))
        result = "duration_limit"
    except OperatorExitRequested:
        result = 'operator_stop_exit'
    except KeyboardInterrupt:
        result = "operator_stop"
    except Exception as exc:
        result, failure = "fault", f"{type(exc).__name__}: {exc}"
        if recorder is not None:
            recorder.event({"event": "fault", "reason": failure})
    finally:
        # Invalidate queued work before the arm stop; an in-flight SDK call may
        # finish, then the child holds feedback position before disconnecting.
        if gripper_worker is not None and gripper_worker_started:
            try:
                gripper_worker.cancel_pending(hold=True)
            except Exception as exc:
                failure = f"{failure or ''}; gripper cancellation failed: {exc}"
                result = "cleanup_fault"
            try:
                # A fault can occur between submit and the regular poll. Drain
                # admission/start events before deciding whether a stop is due.
                collect_gripper_events(gripper_worker, counters, recorder)
            except Exception as exc:
                failure = f"{failure or ''}; gripper completion failed: {exc}"
                result = "cleanup_fault"
        def finish_pending_stop(check, phase, *, update_gate):
            # Completion of an already requested stop retains that request's
            # deadline. Only a separately recorded fault retry gets a new one.
            while check.pending:
                stopped_snapshot = robot.read()
                events = check.observe(stopped_snapshot.joint_deg, time.monotonic_ns(),
                    sample_timestamp_ns=stopped_snapshot.read_finished_ns)
                if update_gate and stop_gate is not None:
                    stop_gate.stop_events(events, arm_attempts=counters.get('arm_attempts', 0))
                record_stop_events([dict(event, stop_phase=phase) for event in events], recorder, counters)
                if check.pending:
                    time.sleep(period)

        pending_completion_failed = False
        if stop_monitor is not None and stop_monitor.pending:
            try:
                finish_pending_stop(stop_monitor, 'original_stop_completion', update_gate=True)
            except Exception as exc:
                pending_completion_failed = True
                failure = f"{failure or ''}; original stop completion failed: {exc}"
                result = 'fault_stop_failed'
        arm_attempts = counters.get('arm_attempts', 0)
        # If the arm has stayed command-locked since its original confirmed
        # stop, finish the current read-only refresh window before deciding
        # whether another SDK stop is necessary. Never reuse an aged proof.
        if (not pending_completion_failed and stop_gate is not None and stop_gate.blocked
                and stop_gate.failure is None and stop_gate.initial_confirmation is not None
                and stop_gate.confirmed_arm_attempts == arm_attempts):
            try:
                while not stop_gate.confirmed_without_new_arm_attempts(arm_attempts, time.monotonic_ns()):
                    stopped_snapshot = robot.read()
                    events = stop_gate.refresh_feedback(stopped_snapshot.joint_deg, time.monotonic_ns(),
                        sample_timestamp_ns=stopped_snapshot.read_finished_ns)
                    for event in events:
                        recorder.event(dict(event, stop_phase='cleanup_readonly_refresh'),
                                       event.get('pc_monotonic_ns'))
                    if stop_gate.failure is not None:
                        raise RuntimeError(str(stop_gate.failure))
                    if not stop_gate.confirmed_without_new_arm_attempts(arm_attempts, time.monotonic_ns()):
                        time.sleep(period)
            except Exception as exc:
                pending_completion_failed = True
                failure = f"{failure or ''}; final stability refresh failed: {exc}"
                result = 'fault_stop_failed'
        already_confirmed = (not pending_completion_failed and stop_gate is not None
                             and stop_gate.confirmed_without_new_arm_attempts(arm_attempts, time.monotonic_ns()))
        if enable_motion and arm_attempts and not already_confirmed:
            try:
                # Retry is a fault-cleanup action, not a new acceptance result
                # for an earlier failed stop. Hardware.stop never writes CANFD.
                phase = ('cleanup_retry' if pending_completion_failed
                         or stop_monitor is not None and stop_monitor.failure is not None
                         or stop_gate is not None and stop_gate.failure is not None
                         else 'final_stop')
                shutdown_check = StopMonitor(timeout_s=stop_timeout_s)
                events = shutdown_check.request(time.monotonic_ns(), snapshot.joint_deg)
                record_stop_events([dict(event, stop_phase=phase) for event in events], recorder, counters)
                report = execute_stop(robot.stop if gripper_worker is not None else getattr(robot, 'stop_all', robot.stop),
                                      counters, recorder)
                if isinstance(report, dict) and report.get('stop_sdk_returned_ns') is not None:
                    events = shutdown_check.acknowledge(report['stop_sdk_returned_ns'])
                    record_stop_events([dict(event, stop_phase=phase) for event in events], recorder, counters)
                finish_pending_stop(shutdown_check, phase, update_gate=False)
            except Exception as exc:
                failure = f"{failure or ''}; stop failed: {exc}"
                result = 'fault_stop_failed'
        elif enable_motion and arm_attempts and already_confirmed and recorder is not None:
            recorder.event({'event': 'cleanup_stop_not_repeated',
                            'reason': 'confirmed_stop_without_new_arm_attempts',
                            'arm_attempts': arm_attempts,
                            'requested_monotonic_ns': stop_gate.requested_ns})
        if haptic_notifier is not None:
            haptic_notifier.close()
        if gripper_worker is not None:
            try:
                # start() already closes a failed worker. Before readiness no
                # jaw request can have been admitted; close without a hold and
                # do not cancel a worker that was never available to runtime.
                events = gripper_worker.close(hold=gripper_worker_started)
                collect_gripper_events(gripper_worker, counters, recorder, events=events)
            except Exception as exc:
                failure = f"{failure or ''}; gripper close failed: {exc}"
                result = "cleanup_fault"
        for name, resource in (("xr", source), ("robot", robot)):
            try:
                resource.close()
            except Exception as exc:
                failure = f"{failure or ''}; {name} close failed: {exc}"
                result = "cleanup_fault"
            if name == "robot" and recorder is not None:
                record_controller_motion_status_events(resource, recorder)
                capture_report = getattr(resource, "metadata", {}).get(
                    "controller_motion_status_capture")
                if isinstance(capture_report, dict) and capture_report.get("enabled"):
                    recorder.event({"event": "controller_motion_status_capture_closed",
                                    **capture_report})
        one_shot_summary = None
        if one_shot is not None:
            try:
                one_shot_summary = one_shot.finish(result, failure)
                if recorder is not None and one_shot_summary is not None:
                    recorder.event({'event': 'one_shot_normal_configuration_restored',
                                    'restore_config': str(one_shot.restore_profile),
                                    'normal_config_unchanged': one_shot_summary['normal_config_unchanged']})
            except Exception as exc:
                failure = f"{failure or ''}; restore failed: {exc}"
                result = 'restore_fault'
        if recorder is not None:
            recorder.close(result=result, error=failure, motion_budget_exhausted=budget.exhausted,
                           motion_budget_deadline_ns=budget.deadline_ns, one_shot=one_shot_summary, **counters)
            if (recorder.camera_error or recorder.telemetry_error) and not failure:
                failure = recorder.camera_error or recorder.telemetry_error
                result = "recording_fault"
        if recorder is not None:
            print(f"已结束并保存：{recorder.path}；结果={result}；{counters}", flush=True)
    if failure:
        raise RuntimeError(failure)
    return {"result": result, **counters}
