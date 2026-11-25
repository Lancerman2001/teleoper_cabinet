"""Operator-controlled RGB-D episodes with read-only robot feedback.

This entry has no control planner, dispatch, homing, gripper or stop calls.
The normal teleoperation entry can use the same recorder independently.
"""
from __future__ import annotations

import time

from .config import validate_config
from .recording import SessionRecorder
from .runtime import print_episode_status, snapshot_recording_timestamp
from .timebase import xr_timing


def run_record_only(config, *, seconds=None):
    validate_config(config)
    if not config["recording"].get("episodes", {}).get("enabled", False):
        raise ValueError("record-episodes 要求 recording.episodes.enabled=true")
    if config["control"].get("gripper_cold_start_test", False):
        raise ValueError("夹爪冷启动配置不能用于相机分段录制")
    from .hardware import RealManBackend, XrSource

    robot = RealManBackend(config["robot"], motion_enabled=False)
    source = XrSource()
    recorder = None
    result, failure = "operator_stop", None
    try:
        device_info = robot.connect()
        source.connect()
        recorder = SessionRecorder(config["recording"]["root"],
            {"config": config, "device_info": device_info, "read_only_robot": True,
             "capture_mode": "read_only_observation", "actuator_calls": 0},
            config["recording"]["camera"], episode_config=config["recording"]["episodes"],
            task_name=config["recording"].get("task_name"))
        print(f"记录目录：{recorder.path}", flush=True)
        if config['recording']['episodes'].get('prewarm', False):
            from .startup_preparation import prepare_camera_only
            prepare_camera_only(recorder, config)
        print("单D435分段采集：初始待机，左Trigger按一下开始、再按一下结束保存；左X待机切换RGB/深度/双流。", flush=True)
        print("机械臂与夹爪仅读取反馈；右手控制键在此入口不执行动作。先松开左手按键。", flush=True)
        started = time.monotonic()
        while seconds is None or time.monotonic() - started < seconds:
            tick = time.monotonic()
            snapshot = robot.read()
            left = source.read_left_controls()
            frame = None
            right_error = None
            try:
                frame = source.read()
            except Exception as exc:
                # Right-hand telemetry is optional in this read-only entry.
                # Left recording keys remain usable without a tracked right hand.
                right_error = f"{type(exc).__name__}: {exc}"
            recorder.state({
                "pc_monotonic_ns": time.monotonic_ns(),
                "state_timestamp_ns": snapshot_recording_timestamp(snapshot),
                "state_timestamp_source": "PC joint/TCP query midpoint estimate; controller sample time unavailable",
                "robot_read_started_ns": snapshot.read_started_ns,
                "robot_read_finished_ns": snapshot.read_finished_ns,
                "joint_query_started_ns": getattr(snapshot, "joint_read_started_ns", None),
                "joint_query_finished_ns": getattr(snapshot, "joint_read_finished_ns", None),
                "joint_deg": snapshot.joint_deg, "actual_pose": snapshot.pose.as_dict(),
                "gripper": snapshot.gripper, "left_controls": left,
                "right_telemetry_error": right_error,
                "xr": None if frame is None else {"timestamp_ns": frame.timestamp_ns,
                    "pose_xyzw": frame.right_pose, "grip": frame.right_grip,
                    "trigger": frame.right_trigger, "a": frame.right_a, "b": frame.right_b},
                "xr_timing": None if frame is None else xr_timing(frame),
                "mode": "read_only_observation", "simulation": False,
                "teleop_command_authorized": False,
                "arm_tx": 0, "gripper_tx": 0, "stop_tx": 0,
            })
            print_episode_status(recorder)
            status = recorder.episode_status or {}
            if status.get("session_stop_requested") is True:
                recorder.episodes.request_stop(timestamp_ns=time.monotonic_ns())
                result = "recording_stop"
                break
            if status.get("error") or status.get("state") == "ERROR":
                raise RuntimeError(f"分段录制失败：{status.get('error') or status}")
            time.sleep(max(0, 1 / config["control"]["rate_hz"] - (time.monotonic() - tick)))
        else:
            result = "time_limit"
    except KeyboardInterrupt:
        pass
    except Exception as exc:
        result, failure = "fault", f"{type(exc).__name__}: {exc}"
    finally:
        for resource in (source, robot):
            try:
                resource.close()
            except Exception as exc:
                failure = f"{failure or ''}; cleanup: {exc}"
                result = "fault"
        if recorder is not None:
            recorder.close(result=result, error=failure, arm_tx=0, gripper_tx=0, stop_tx=0)
            if recorder.metadata.get("episode_recording_failed") and failure is None:
                failure = "分段录制未完整完成，请检查 episode.json 和会话记录"
    if failure:
        raise RuntimeError(failure)
    return {"result": result, "session": None if recorder is None else str(recorder.path), "read_only_robot": True,
            "arm_tx": 0, "gripper_tx": 0, "stop_tx": 0,
            "episode_recording": None if recorder is None else recorder.episode_status}
