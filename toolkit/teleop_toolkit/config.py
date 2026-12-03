from __future__ import annotations

from copy import deepcopy
from pathlib import Path

import numpy as np
import yaml

from .camera_profiles import validate_camera_serials
from .stop_monitor import MAX_STOP_CONFIRMATION_TIMEOUT_S
from .recording_paths import task_name as validate_task_name, task_root


DEFAULT_CONFIG = Path(__file__).resolve().parents[1] / "config.yaml"


def load_config(path=DEFAULT_CONFIG):
    path = Path(path).expanduser().resolve()
    try:
        with path.open(encoding="utf-8") as stream:
            config = yaml.safe_load(stream)
    except yaml.YAMLError as exc:
        raise ValueError(f"YAML 格式无效：{path}: {exc}") from exc
    if not isinstance(config, dict):
        raise ValueError("配置必须为 YAML 对象")
    validate_config(config)
    config = deepcopy(config)
    config["_config_path"] = str(path)
    root = Path(config["recording"]["root"]).expanduser()
    config["recording"]["root"] = str((path.parent / root).resolve() if not root.is_absolute() else root)
    if "task_name" in config["recording"]:
        task_root(config["recording"]["root"], config["recording"]["task_name"])
    return config


def validate_config(config, motion=False):
    errors = []
    for section in ("robot", "control", "alignment", "safety", "recording"):
        if not isinstance(config.get(section), dict):
            errors.append(f"{section} 必须为对象")
    if errors:
        raise ValueError("\n".join(errors))

    def number(section, key, *, minimum=0, inclusive=False, maximum=None, integer=False):
        raw = config[section].get(key)
        try:
            value = float(raw)
            good = isinstance(raw, (int, float)) and not isinstance(raw, bool) and np.isfinite(value)
            good &= value >= minimum if inclusive else value > minimum
            good &= maximum is None or value <= maximum
            good &= not integer or value.is_integer()
        except (ValueError, TypeError, OverflowError):
            good = False
        if not good:
            errors.append(f"{section}.{key} 数值无效")

    robot = config["robot"]
    capture_motion_status = robot.get("capture_controller_motion_status", False)
    if type(capture_motion_status) is not bool:
        errors.append("robot.capture_controller_motion_status 必须为布尔值")
    cold_test = config["control"].get("gripper_cold_start_test", False)
    cold_start = robot.get("gripper_cold_start", False)
    if type(cold_test) is not bool:
        errors.append("control.gripper_cold_start_test 必须为布尔值")
    if type(cold_start) is not bool:
        errors.append("robot.gripper_cold_start 必须为布尔值")
    if (cold_test is True) != (cold_start is True):
        errors.append("control.gripper_cold_start_test 与 robot.gripper_cold_start 必须同时为 true")
    cold_gripper_only = cold_test is True and cold_start is True
    if not isinstance(robot.get("ip"), str) or not robot["ip"].strip():
        errors.append("robot.ip 未配置")
    if robot.get("model") != "RML63III-6FB":
        errors.append("robot.model 不在已支持型号中")
    stop_mode = robot.get("stop_mode", "slow")
    if stop_mode not in ("slow", "quick"):
        errors.append("robot.stop_mode 只能为 slow 或 quick")
    stop_hold = robot.get("stop_hold_current_joint", False)
    if type(stop_hold) is not bool:
        errors.append("robot.stop_hold_current_joint 必须为布尔值")
    if stop_hold is True:
        errors.append("robot.stop_hold_current_joint=true 已停用：停止期间禁止发送新的CANFD保持目标")
    number("robot", "port", maximum=65535, integer=True)
    if config["control"].get("backend") not in ("joint", "pose"):
        errors.append("control.backend 只能为 joint 或 pose")
    trial_mode = config["control"].get("trial_mode", False)
    if type(trial_mode) is not bool:
        errors.append("control.trial_mode 必须为布尔值")
    one_shot = config["control"].get("one_shot_free_workspace", False)
    if type(one_shot) is not bool:
        errors.append("control.one_shot_free_workspace 必须为布尔值")
    if one_shot is True and trial_mode is not True:
        errors.append("one_shot_free_workspace 只能在 trial_mode 下使用")
    free_workspace_trial = one_shot is True and trial_mode is True
    verify_stop = config["control"].get("verify_grip_stop", False)
    if type(verify_stop) is not bool:
        errors.append("control.verify_grip_stop 必须为布尔值")
    speedup = config["control"].get("one_shot_speedup_trial", False)
    if type(speedup) is not bool:
        errors.append("control.one_shot_speedup_trial 必须为布尔值")
    full_function = config["control"].get("full_function_trial", False)
    if type(full_function) is not bool:
        errors.append("control.full_function_trial 必须为布尔值")
    speed_experiment = config['control'].get('speed_experiment', False)
    if type(speed_experiment) is not bool:
        errors.append('control.speed_experiment 必须为布尔值')
    if full_function is True and speedup is True:
        errors.append("full_function_trial 与 one_shot_speedup_trial 不能同时启用")
    unlimited_budget = config["control"].get("unlimited_motion_budget", False)
    if type(unlimited_budget) is not bool:
        errors.append("control.unlimited_motion_budget 必须为布尔值")
    if unlimited_budget is True and not (free_workspace_trial and (
            speedup is True or full_function is True)):
        errors.append("unlimited_motion_budget 仅允许用于单次 free-workspace speedup 或 full_function 试验")
    verify_before_speedup = config["control"].get("verify_stop_before_speedup", False)
    if type(verify_before_speedup) is not bool:
        errors.append("control.verify_stop_before_speedup 必须为布尔值")
    if speedup is True:
        if not free_workspace_trial:
            errors.append("one_shot_speedup_trial 仅允许用于 one_shot_free_workspace 和 trial_mode")
        if config["control"].get("backend") != "joint":
            errors.append("one_shot_speedup_trial 要求 joint 后端")
        if verify_stop is not True:
            errors.append("one_shot_speedup_trial 要求 verify_grip_stop 为 true")
        if verify_before_speedup is not True:
            errors.append("one_shot_speedup_trial 要求 verify_stop_before_speedup 为 true")
    speedup_allowed = (speedup is True and free_workspace_trial
                       and config["control"].get("backend") == "joint"
                       and verify_stop is True and stop_hold is False
                       and stop_mode == "quick" and verify_before_speedup is True)
    restore_key = "one_shot_restore_config"
    restore_path = config["control"].get(restore_key)
    if restore_key in config["control"] or free_workspace_trial:
        try:
            if not isinstance(restore_path, str) or not restore_path.strip():
                raise ValueError()
            Path(restore_path).expanduser().resolve()
        except (TypeError, ValueError, OSError, RuntimeError):
            errors.append("control.one_shot_restore_config 必须为非空可解析路径字符串")
    if free_workspace_trial:
        if stop_mode != "quick":
            errors.append("one_shot_free_workspace 要求 robot.stop_mode 为 quick")
        if verify_stop is not True:
            errors.append("one_shot_free_workspace 要求 control.verify_grip_stop 为 true")
    arm_enabled = config["control"].get("arm_enabled", True)
    if type(arm_enabled) is not bool:
        errors.append("control.arm_enabled 必须为布尔值")
    initial = config['control'].get('initial_position', {})
    if not isinstance(initial, dict) or type(initial.get('enabled', False)) is not bool:
        errors.append('control.initial_position 及 enabled 格式无效')
    else:
        if type(initial.get('move_on_startup', True)) is not bool:
            errors.append('control.initial_position.move_on_startup 必须为布尔值')
        return_on_grip = initial.get('return_on_left_grip', False)
        if type(return_on_grip) is not bool:
            errors.append('control.initial_position.return_on_left_grip 必须为布尔值')
        elif return_on_grip and initial.get('enabled'):
            episode_options = config['recording'].get('episodes', {})
            fine_options = config['control'].get('fine', {})
            if (not isinstance(fine_options, dict) or fine_options.get('enabled') is not True
                    or not isinstance(episode_options, dict)
                    or episode_options.get('enabled') is not True
                    or episode_options.get('stop_session_on_trigger') is not True):
                errors.append('左Grip回位要求启用摇杆输入与左Trigger结束录制')
        if initial.get('enabled'):
            if arm_enabled is not True or not free_workspace_trial:
                errors.append('initial_position 要求启用机械臂的单次全功能遥操作')
            try:
                q = initial['joint_deg']
                if (not isinstance(q, list) or len(q) != 6
                        or any(isinstance(x, bool) or not isinstance(x, (int, float)) or not np.isfinite(x) for x in q)):
                    raise ValueError()
            except (KeyError, TypeError, ValueError):
                errors.append('control.initial_position.joint_deg 要求六个有限关节角度，单位度')
            episode_options = config['recording'].get('episodes', {})
            if not isinstance(episode_options, dict) or episode_options.get('prewarm') is not True:
                errors.append('initial_position 要求启用 recording.episodes.prewarm')
        for key, default, low, high, integer in (
                ('speed_percent', 5, 1, 10, True), ('timeout_s', 60, 1, 180, False),
                ('tolerance_deg', .5, .01, 1., False)):
            value = initial.get(key, default)
            if (isinstance(value, bool) or not isinstance(value, (int, float)) or not np.isfinite(value)
                    or not low <= value <= high or integer and type(value) is not int):
                errors.append(f'control.initial_position.{key} 无效')
    gripper_startup = config["control"].get("gripper_startup_in_teleop", False)
    if type(gripper_startup) is not bool:
        errors.append("control.gripper_startup_in_teleop 必须为布尔值")
    if gripper_startup and (arm_enabled is not True or config["control"].get("gripper_enabled") is not True
                            or cold_gripper_only):
        errors.append("gripper_startup_in_teleop 要求普通遥操作启用机械臂和夹爪")
    if stop_hold is True and arm_enabled is not True:
        errors.append("stop_hold_current_joint 要求 control.arm_enabled 为 true")
    if speedup is True and arm_enabled is not True:
        errors.append("one_shot_speedup_trial 要求 control.arm_enabled 为 true")
    for key, maximum in (("rate_hz", 100), ("scale_factor", 2), ("grip_threshold", 1),
                         ("rotation_alpha", 1), ("gripper_rate_hz", 20)):
        number("control", key, maximum=maximum)
    for key in ("gripper_open", "gripper_close"):
        number("control", key, maximum=1000, integer=True)
    if type(config["control"].get("refresh_input_after_feedback", False)) is not bool:
        errors.append("control.refresh_input_after_feedback 必须为布尔值")
    rotation_filter = config["control"].get("rotation_filter", {})
    if not isinstance(rotation_filter, dict):
        errors.append("control.rotation_filter 必须为对象")
    else:
        if type(rotation_filter.get("adaptive", False)) is not bool:
            errors.append("control.rotation_filter.adaptive 必须为布尔值")
        for key, default, low, high in (("speed_coefficient", .1, 0, 1),
                                       ("derivative_cutoff_hz", 1., .1, 20)):
            value = rotation_filter.get(key, default)
            if (isinstance(value, bool) or not isinstance(value, (int, float))
                    or not np.isfinite(value) or not low <= value <= high):
                errors.append(f"control.rotation_filter.{key} 数值无效")
    telemetry = config["recording"].get("telemetry", {})
    if not isinstance(telemetry, dict):
        errors.append("recording.telemetry 必须为对象")
    else:
        if type(telemetry.get("async", False)) is not bool:
            errors.append("recording.telemetry.async 必须为布尔值")
        queue_size = telemetry.get("queue_size", 2048)
        if type(queue_size) is not int or not 16 <= queue_size <= 8192:
            errors.append("recording.telemetry.queue_size 必须为16至8192的整数")
    if type(config["control"].get("gripper_enabled")) is not bool:
        errors.append("control.gripper_enabled 必须为布尔值")
    fine = config['control'].get('fine', {})
    fine_high_speed = False
    if not isinstance(fine, dict):
        errors.append('control.fine 必须为对象')
    else:
        for key in ('enabled', 'axes_confirmed', 'high_speed', 'wait_for_feedback'):
            if type(fine.get(key, False)) is not bool:
                errors.append(f'control.fine.{key} 必须为布尔值')
        fine_high_speed = fine.get('high_speed', False) is True
        # Explicit full-function profiles retain separate fine/coarse caps.
        # Legacy profiles keep their existing admission and rate limits.
        fine_linear_cap = .32 if speed_experiment is True else (.06 if fine_high_speed else .04)
        fine_angular_cap = 120. if speed_experiment is True else 24.
        fine_position_lead_cap = .008 if speed_experiment is True else .005
        fine_orientation_lead_cap = 5. if speed_experiment is True else 3.
        if fine.get('enabled', False):
            if config['control'].get('backend') != 'joint' or arm_enabled is not True:
                errors.append('拨杆精调要求joint后端且arm_enabled=true')
            if speedup is True or cold_gripper_only:
                errors.append('拨杆精调不能与提速试验或夹爪冷启动专项同时启用')
            if motion and fine.get('axes_confirmed') is not True:
                errors.append('拨杆方向/回中范围尚未只读核对：control.fine.axes_confirmed=false')
        for key, default, low, high in (
                ('deadzone', .15, .01, .5), ('response_exponent', 2., 1., 4.),
                ('linear_speed_m_s', .005, .0001, fine_linear_cap if full_function is True else .01),
                ('j6_speed_deg_s', 3., .1, fine_angular_cap if full_function is True else 6.),
                ('max_position_lead_m', .002, .0001, fine_position_lead_cap),
                ('max_orientation_lead_deg', 2., .1, fine_orientation_lead_cap)):
            value = fine.get(key, default)
            if (isinstance(value, bool) or not isinstance(value, (int, float))
                    or not np.isfinite(value) or not low <= value <= high):
                errors.append(f'control.fine.{key} 数值无效')
        for key, maximum in (('max_linear_speed_m_s', fine_linear_cap),
                             ('max_angular_speed_deg_s', fine_angular_cap),
                             ('max_joint_velocity_deg_s', 128. if speed_experiment is True else 24.),
                             ('max_joint_step_deg', 2.56 if speed_experiment is True else .48)):
            if key not in fine:
                continue
            if full_function is not True:
                errors.append(f'control.fine.{key} 要求 full_function_trial=true')
            value = fine[key]
            if (isinstance(value, bool) or not isinstance(value, (int, float))
                    or not np.isfinite(value) or not 0 < value <= maximum):
                errors.append(f'control.fine.{key} 必须大于0且不超过{maximum}')
        signs = fine.get('axis_signs', {})
        if (not isinstance(signs, dict) or set(signs)-{'right_x','right_y','left_x','left_y'}
                or any(type(v) not in (int, float) or v not in (-1, 1) for v in signs.values())):
            errors.append('control.fine.axis_signs 仅允许四个摇杆轴且取值为±1')
    episodes = config["recording"].get("episodes", {})
    full_function_requirements = (
        (free_workspace_trial, "one_shot_free_workspace 和 trial_mode"),
        (config["control"].get("backend") == "joint", "joint 后端"),
        (arm_enabled is True, "control.arm_enabled=true"),
        (config["control"].get("gripper_enabled") is True, "control.gripper_enabled=true"),
        (isinstance(fine, dict) and fine.get("enabled") is True, "control.fine.enabled=true"),
        (isinstance(episodes, dict) and episodes.get("enabled") is True, "recording.episodes.enabled=true"),
        (verify_stop is True, "control.verify_grip_stop=true"),
        (stop_mode == "quick", "robot.stop_mode=quick"),
        (stop_hold is False, "robot.stop_hold_current_joint=false"),
    )
    if full_function is True:
        for satisfied, requirement in full_function_requirements:
            if not satisfied:
                errors.append(f"full_function_trial 要求 {requirement}")
    full_function_allowed = (full_function is True and speedup is False
                             and all(item[0] for item in full_function_requirements))
    experiment_budget = config['control'].get('motion_budget_s')
    experiment_budget_valid = (type(experiment_budget) in (int, float)
        and np.isfinite(experiment_budget) and 0 < experiment_budget <= 60)
    unlimited_experiment_valid = (unlimited_budget is True
        and 'motion_budget_s' in config['control'] and experiment_budget is None)
    speed_experiment_allowed = (speed_experiment is True and full_function_allowed
        and 'verify_stop_before_speedup' in config['control']
        and type(verify_before_speedup) is bool and (
            unlimited_budget is False and experiment_budget_valid or unlimited_experiment_valid))
    if speed_experiment is True and not speed_experiment_allowed:
        errors.append('control.speed_experiment 要求完整全功能试验，并显式设置布尔值 verify_stop_before_speedup'
                      '；限时模式需0到60秒的正数预算，无限时模式需显式unlimited_motion_budget=true和motion_budget_s=null')
    if fine_high_speed and not full_function_allowed:
        errors.append('control.fine.high_speed 要求完整的 full_function_trial 配置和停稳保护')
    if cold_gripper_only:
        if arm_enabled is not False:
            errors.append("gripper_cold_start_test 要求 control.arm_enabled 为 false")
        if config["control"].get("gripper_enabled") is not True:
            errors.append("gripper_cold_start_test 要求 control.gripper_enabled 为 true")
        for key in ("one_shot_free_workspace", "one_shot_speedup_trial", "full_function_trial",
                    "verify_grip_stop", "verify_stop_before_speedup"):
            if config["control"].get(key, False) is not False:
                errors.append(f"gripper_cold_start_test 不允许 control.{key}")
        if stop_hold is not False:
            errors.append("gripper_cold_start_test 不允许 robot.stop_hold_current_joint")
    number("control", "rotation_deadband_deg", inclusive=True)
    if unlimited_budget is True and "motion_budget_s" not in config["control"]:
        errors.append("unlimited_motion_budget 要求 control.motion_budget_s 显式设为 null")
    if unlimited_budget is True and config["control"].get("motion_budget_s") is not None:
        errors.append("unlimited_motion_budget 要求 control.motion_budget_s 设为 null")
    if "motion_budget_s" in config["control"] and not (
            unlimited_budget is True and config["control"]["motion_budget_s"] is None):
        number("control", "motion_budget_s")
    for key in ("trigger_on", "trigger_off"):
        number("alignment", key, inclusive=True, maximum=1)
    try:
        if not config["alignment"]["trigger_off"] < config["alignment"]["trigger_on"]:
            errors.append("trigger_off 必须小于 trigger_on")
    except (TypeError, KeyError):
        pass
    for key, proper in (("xr_axis_convention", False), ("tool_axes_in_controller", True)):
        try:
            matrix = np.asarray(config["alignment"][key], dtype=float)
            determinant = np.linalg.det(matrix) if matrix.shape == (3, 3) else 0
            good = matrix.shape == (3, 3) and np.isfinite(matrix).all()
            good = good and np.allclose(matrix.T @ matrix, np.eye(3), atol=1e-6)
            good = good and np.isclose(determinant if proper else abs(determinant), 1, atol=1e-6)
            if not good:
                errors.append(f"alignment.{key} 轴矩阵无效")
        except (ValueError, TypeError, KeyError):
            errors.append(f"alignment.{key} 轴矩阵无效")
    for key in ("xr_timeout_ms", "startup_timeout_s", "max_linear_speed_m_s", "max_angular_speed_deg_s",
                "max_joint_velocity_deg_s", "max_joint_step_deg", "max_joint_tracking_error_deg",
                "max_position_lead_m", "max_orientation_lead_deg", "xr_jump_position_m", "xr_jump_angle_deg"):
        number("safety", key)
    if "joint_limit_margin_deg" in config["safety"]:
        number("safety", "joint_limit_margin_deg", inclusive=True, maximum=30)
    if unlimited_budget is True or full_function is True:
        guard_name = "full_function_trial" if full_function is True else "unlimited_motion_budget"
        joint_margin = config["safety"].get("joint_limit_margin_deg", 0)
        if (isinstance(joint_margin, bool) or not isinstance(joint_margin, (int, float))
                or not np.isfinite(joint_margin) or joint_margin < 10):
            errors.append(f"{guard_name} 要求 safety.joint_limit_margin_deg 至少为 10 度")
        stop_timeout = config["safety"].get("stop_confirmation_timeout_s")
        if (isinstance(stop_timeout, bool) or not isinstance(stop_timeout, (int, float))
                or not np.isfinite(stop_timeout)
                or not 2 <= stop_timeout <= MAX_STOP_CONFIRMATION_TIMEOUT_S):
            errors.append(f"{guard_name} 要求 safety.stop_confirmation_timeout_s 为 2 到 2.5 秒")
    if "stop_confirmation_timeout_s" in config["safety"]:
        number("safety", "stop_confirmation_timeout_s", minimum=.12,
               maximum=MAX_STOP_CONFIRMATION_TIMEOUT_S)
    number("safety", "ik_backtrack_steps", maximum=12, integer=True)
    if config["safety"].get("intent_policy", "hold") not in ("hold", "bounded"):
        errors.append("safety.intent_policy 只能为 hold 或 bounded")
    progress_policy = config["safety"].get("pose_progress_policy", "coupled")
    if not isinstance(progress_policy, str) or progress_policy not in ("coupled", "independent"):
        errors.append("safety.pose_progress_policy 只能为 coupled 或 independent")
    if "command_workspace_margin_m" in config["safety"]:
        number("safety", "command_workspace_margin_m", inclusive=True)
    if free_workspace_trial:
        if config["safety"].get("intent_policy", "hold") != "bounded":
            errors.append("one_shot_free_workspace 要求 safety.intent_policy 为 bounded")
        if config["safety"].get("command_workspace_margin_m", 0) != 0:
            errors.append("one_shot_free_workspace 要求 command_workspace_margin_m 为 0")
    for key in ("axes_confirmed", "emergency_stop_confirmed"):
        if type(config["safety"].get(key)) is not bool:
            errors.append(f"safety.{key} 必须为布尔值")
        elif motion and config["safety"][key] is not True and not (
                key == "axes_confirmed" and (trial_mode is True or arm_enabled is False)):
            errors.append(f"safety.{key} 尚未完成现场确认")
    workspace = config["safety"].get("workspace")
    if not isinstance(workspace, dict):
        errors.append("safety.workspace 必须为对象")
        workspace = {}
    for axis in "xyz":
        bounds = workspace.get(axis)
        if not isinstance(bounds, dict):
            errors.append(f"workspace.{axis} 缺失")
            continue
        lo, hi = bounds.get("min"), bounds.get("max")
        if free_workspace_trial:
            if "min" not in bounds or "max" not in bounds or lo is not None or hi is not None:
                errors.append(f"one_shot_free_workspace 要求 workspace.{axis} 显式 min/max 全为 null")
            continue
        if lo is None and hi is None and (not motion or cold_gripper_only):
            continue
        try:
            if isinstance(lo, bool) or isinstance(hi, bool) or not np.isfinite([lo, hi]).all() or lo >= hi:
                raise ValueError()
        except (ValueError, TypeError):
            errors.append(f"workspace.{axis} 需要有限的 min < max")
    margin = config["safety"].get("command_workspace_margin_m", 0)
    if isinstance(margin, (int, float)) and not isinstance(margin, bool) and np.isfinite(margin) and margin >= 0:
        for axis in "xyz":
            bounds = workspace.get(axis, {})
            if not isinstance(bounds, dict):
                continue
            lo, hi = bounds.get("min"), bounds.get("max")
            if (isinstance(lo, (int, float)) and not isinstance(lo, bool)
                    and isinstance(hi, (int, float)) and not isinstance(hi, bool)
                    and np.isfinite([lo, hi]).all() and hi > lo and 2 * margin >= hi - lo):
                errors.append(f"command_workspace_margin_m 必须小于 workspace.{axis} 宽度的一半")
    if motion and trial_mode is True and not cold_gripper_only:
        # First live direction validation does not claim independently verified
        # axes. Translation gain changes the requested displacement, while
        # Cartesian/joint rates, workspace and duration remain independently bounded.
        if config["control"].get("backend") != "joint":
            errors.append("受限方向试动必须使用 joint 后端")
        rate_factor = 3 if speed_experiment_allowed else (2 if (speedup_allowed or full_function_allowed) else 1)
        caps = [("control", "scale_factor", 1.0 if free_workspace_trial else .8),
                ("safety", "max_linear_speed_m_s", .02 * rate_factor),
                ("safety", "max_angular_speed_deg_s", 6 * rate_factor),
                ("safety", "max_joint_velocity_deg_s", 8 * rate_factor),
                ("safety", "max_joint_step_deg", .16 * rate_factor)]
        for section, key, maximum in caps:
            raw = config[section].get(key)
            if not isinstance(raw, (int, float)) or isinstance(raw, bool) or not np.isfinite(raw) or not 0 < raw <= maximum:
                errors.append(f"受限方向试动要求 {section}.{key} ≤ {maximum}")
        budget = config["control"].get("motion_budget_s", 10)
        if not unlimited_budget and (
                not isinstance(budget, (int, float)) or isinstance(budget, bool)
                or not np.isfinite(budget) or not 0 < budget <= 60):
            errors.append("受限方向试动的运动预算必须大于 0 且不超过 60 秒")
        for axis in (() if free_workspace_trial else "xyz"):
            try:
                lo, hi = workspace[axis]["min"], workspace[axis]["max"]
                if not np.isfinite([lo, hi]).all() or not 0 < hi - lo <= .100000001:
                    raise ValueError()
            except (KeyError, TypeError, ValueError):
                errors.append(f"受限方向试动要求 workspace.{axis} 总宽度不超过 0.10 m")
    recording = config["recording"]
    if not isinstance(recording.get("root"), str) or not recording["root"].strip():
        errors.append("recording.root 无效")
    elif "task_name" in recording:
        try:
            if recording["task_name"] is None:
                raise ValueError("任务名不能为空")
            validate_task_name(recording["task_name"])
        except (ValueError, OSError, RuntimeError) as exc:
            errors.append(f"recording.task_name 无效：{exc}")
    camera = recording.get("camera")
    if not isinstance(camera, dict):
        errors.append("recording.camera 必须为对象")
    else:
        if type(camera.get("enabled")) is not bool:
            errors.append("recording.camera.enabled 必须为布尔值")
        if cold_gripper_only and camera.get("enabled") is not False:
            errors.append("gripper_cold_start_test 要求 recording.camera.enabled 为 false")
        if not isinstance(camera.get("source"), (str, int)) or isinstance(camera.get("source"), bool):
            errors.append("recording.camera.source 需要设备编号或路径")
        for key in ("width", "height", "fps"):
            value = camera.get(key)
            if isinstance(value, bool) or not isinstance(value, (int, float)) or not np.isfinite(value) or value <= 0:
                errors.append(f"recording.camera.{key} 无效")
    episodes = recording.get("episodes", {"enabled": False})
    if not isinstance(episodes, dict):
        errors.append("recording.episodes 必须为对象")
    else:
        enabled = episodes.get("enabled", False)
        if type(enabled) is not bool:
            errors.append("recording.episodes.enabled 必须为布尔值")
        if type(episodes.get("stop_session_on_trigger", False)) is not bool:
            errors.append("recording.episodes.stop_session_on_trigger 必须为布尔值")
        if type(episodes.get("states_only_while_recording", False)) is not bool:
            errors.append("recording.episodes.states_only_while_recording 必须为布尔值")
        if episodes.get("states_only_while_recording") is True and enabled is not True:
            errors.append("仅录制期间保存关节状态要求启用分段录制")
        if type(episodes.get('prewarm', False)) is not bool:
            errors.append('recording.episodes.prewarm 必须为布尔值')
        if episodes.get('prewarm') is True and enabled is not True:
            errors.append('相机预热要求启用分段录制')
        if episodes.get("mode", "rgb") not in ("rgb", "depth", "rgbd"):
            errors.append("recording.episodes.mode 只能为 rgb/depth/rgbd")
        if episodes.get("input_platform", "pico4u") != "pico4u":
            errors.append("recording.episodes.input_platform 当前仅支持本项目的 pico4u")
        if enabled and isinstance(camera, dict) and camera.get("enabled"):
            errors.append("分段D435录制与旧OpenCV相机不可同时启用")
        if enabled and cold_gripper_only:
            errors.append("夹爪冷启动专项不启用分段相机录制")
        limits = {"queue_size": (8, 2048, True), "input_timeout_ms": (50, 1000, False),
                  "prewarm_s": (0.1, 10, False),
                  "reconnect_timeout_ms": (250, 10000, False),
                  "max_state_gap_ms": (1, 2000, False), "pairing_max_gap_ms": (1, 2000, False),
                  "close_timeout_s": (0.1, 10, False), "jpeg_quality": (1, 100, True),
                  "max_joint_delta_deg": (0.01, 90, False), "state_cache_size": (4, 4096, True),
                  "pending_frame_limit": (1, 256, True), "pairing_wait_ms": (1, 1000, False),
                  "startup_timeout_s": (1, 60, False), "save_timeout_s": (0.1, 30, False),
                  "camera_stall_timeout_s": (0.1, 30, False)}
        for key, (lo, hi, integer) in limits.items():
            if key not in episodes:
                continue
            value = episodes[key]
            if (isinstance(value, bool) or not isinstance(value, (int, float))
                    or not np.isfinite(value) or not lo <= value <= hi
                    or integer and not float(value).is_integer()):
                errors.append(f"recording.episodes.{key} 无效")
        rs_camera = episodes.get("camera", {})
        if not isinstance(rs_camera, dict):
            errors.append("recording.episodes.camera 必须为对象")
        else:
            serial = rs_camera.get("serial")
            if serial is not None and (not isinstance(serial, str) or not serial.strip()):
                errors.append("recording.episodes.camera.serial 需要非空字符串或 null")
            for key, default, maximum in (("width", 640, 1920), ("height", 480, 1080), ("fps", 30, 60)):
                value = rs_camera.get(key, default)
                if (isinstance(value, bool) or not isinstance(value, int) or not 1 <= value <= maximum):
                    errors.append(f"recording.episodes.camera.{key} 无效")
        if 'cameras' in episodes:
            try:
                validate_camera_serials(episodes['cameras'])
            except ValueError as exc:
                errors.append(str(exc))
            if isinstance(rs_camera, dict) and rs_camera.get('serial') is not None:
                errors.append('配置多相机时，序列号统一填写在 recording.episodes.cameras')
    if errors:
        raise ValueError("配置检查失败：\n- " + "\n- ".join(errors))
    return config
