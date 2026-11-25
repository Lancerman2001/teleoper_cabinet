from __future__ import annotations

import argparse
from copy import deepcopy
import hashlib
import importlib
import json
from pathlib import Path
import sys
import time
import unittest

import yaml

from . import __version__
from .config import DEFAULT_CONFIG, load_config, validate_config
from .recording import jsonable


ROOT = Path(__file__).resolve().parents[1]


def verify(config, report=None):
    results = {}
    for module in ("numpy", "yaml", "PIL", "cv2", "Robotic_Arm.rm_robot_interface", "xrobotoolkit_sdk"):
        try:
            imported = importlib.import_module(module)
            results[module] = {"ok": True, "version": getattr(imported, "__version__", "installed")}
        except Exception as exc:
            results[module] = {"ok": False, "error": str(exc)}
    suite = unittest.defaultTestLoader.discover(str(ROOT / "tests"))
    result = unittest.TextTestRunner(stream=sys.stdout, verbosity=1).run(suite)
    hashes = {str(p.relative_to(ROOT)): hashlib.sha256(p.read_bytes()).hexdigest()
              for p in sorted((ROOT / "teleop_toolkit").glob("*.py"))}
    data = {"version": __version__, "offline": True, "hardware_connected": False,
            "imports": results, "tests_run": result.testsRun, "tests_passed": result.wasSuccessful(),
            "failures": len(result.failures), "errors": len(result.errors), "source_sha256": hashes,
            "config": config["_config_path"]}
    destination = Path(report).expanduser() if report else ROOT / "verification.json"
    destination.write_text(json.dumps(data, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print(json.dumps({"report": str(destination), "tests_run": result.testsRun,
                      "tests_passed": result.wasSuccessful(), "imports": results}, ensure_ascii=False, indent=2))
    return 0 if result.wasSuccessful() and all(item["ok"] for item in results.values()) else 1


def prepare(config, args):
    from .hardware import RealManBackend

    if not 0 < args.half_width_m <= 0.2:
        raise ValueError("half-width-m 必须大于 0，且不超过 0.2")
    destination = Path(args.output).expanduser().resolve()
    if destination.exists():
        raise FileExistsError(f"保留已有配置，请选择新的 --output 路径：{destination}")
    backend = RealManBackend(config["robot"], motion_enabled=False)
    try:
        metadata = backend.connect()
        state = backend.read()
        result = deepcopy(config)
        result.pop("_config_path", None)
        result["safety"]["axes_confirmed"] = False
        result["safety"]["emergency_stop_confirmed"] = False
        result["safety"]["workspace"] = {
            axis: {"min": float(state.pose.position[i] - args.half_width_m),
                   "max": float(state.pose.position[i] + args.half_width_m)} for i, axis in enumerate("xyz")}
        destination.parent.mkdir(parents=True, exist_ok=True)
        with destination.open("x", encoding="utf-8") as stream:
            yaml.safe_dump(result, stream, allow_unicode=True, sort_keys=False)
        destination.with_suffix(".preparation.json").write_text(
            json.dumps(jsonable({"read_only": True, "actuator_calls": 0, "device_info": metadata,
                                 "pose": state.pose.as_dict(), "joint_deg": state.joint_deg,
                                 "workspace_is_only_tcp_box": True}), ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
        print(f"已生成锁定草案：{destination}")
    finally:
        backend.close()


def status(config):
    from .hardware import RealManBackend

    backend = RealManBackend(config["robot"], motion_enabled=False)
    try:
        metadata = backend.connect()
        state = backend.read()
        print(json.dumps(jsonable({"read_only": True, "metadata": metadata,
                                  "joint_deg": state.joint_deg, "pose": state.pose.as_dict(),
                                  "gripper": state.gripper}), ensure_ascii=False, indent=2))
    finally:
        backend.close()


def xr_inputs(seconds=None):
    from .hardware import InputUnavailable, XrSource

    source = XrSource()
    try:
        source.connect()
        started = time.monotonic()
        while seconds is None or time.monotonic() - started < seconds:
            try:
                frame = source.read()
                print(json.dumps(jsonable(vars(frame)), ensure_ascii=False), flush=True)
            except InputUnavailable as exc:
                print(f"等待有效输入：{exc}", flush=True)
            time.sleep(0.1)
    except KeyboardInterrupt:
        pass
    finally:
        source.close()


def left_inputs(seconds=None):
    from .hardware import XrSource
    from .xr_recording_stream import XRRecordingStream

    source = XrSource()
    stream = XRRecordingStream()
    try:
        source.connect()
        print("PICO4U左手按键回读；型号依据用户说明，SDK接口为XRoboToolkit。")
        print("只显示输入。依次松开、按Grip、Trigger、X、Y，再分别松开。Ctrl+C结束。", flush=True)
        started = time.monotonic()
        while seconds is None or time.monotonic() - started < seconds:
            row = source.read_left_controls()
            row["xr_connection_events"] = stream.update(row)
            row["xr_stream_online"] = stream.online
            row["xr_connection_generation"] = stream.generation
            print(json.dumps(row, ensure_ascii=False), flush=True)
            time.sleep(0.2)
    except KeyboardInterrupt:
        pass
    finally:
        source.close()


def motion_inputs(config, seconds=None):
    from .hardware import XrSource
    from .fine_control import select_stick_axes

    source = XrSource()
    options = config['control'].get('fine', {})
    stamp, changed_ns = None, None
    try:
        source.connect()
        print('双拨杆只读回读：不连接机械臂或相机。逐一回中、向左/右/上/下拨动，并按左实体Y。', flush=True)
        started = time.monotonic()
        while seconds is None or time.monotonic()-started < seconds:
            sample = source.read_motion_controls()
            now = time.monotonic_ns()
            if sample.get('valid'):
                if sample['timestamp_ns'] != stamp:
                    stamp, changed_ns = sample['timestamp_ns'], now
                sample['progressing'] = changed_ns is not None and now-changed_ns <= config['safety']['xr_timeout_ms']*1e6
                selected = select_stick_axes(sample['right_axis'], sample['left_axis'],
                    deadzone=options.get('deadzone', .15),
                    response_exponent=options.get('response_exponent', 2.),
                    axis_signs=options.get('axis_signs'))
                sample['selected_axes'] = [vars(x) for x in selected]
            print(json.dumps(sample, ensure_ascii=False), flush=True)
            time.sleep(.1)
    except KeyboardInterrupt:
        pass
    finally:
        source.close()


def build_parser():
    parser = argparse.ArgumentParser(description="PICO / RealMan 增量遥操作工具包：Trigger 对齐，Grip 接合，A/B 夹爪")
    parser.add_argument("--version", action="version", version=__version__)
    parser.add_argument("--config", default=str(DEFAULT_CONFIG), help="配置文件")
    commands = parser.add_subparsers(dest="command")
    descriptions = {
        "verify": "离线检查依赖与模拟测试，不连接设备",
        "demo": "完全模拟手柄/机械臂/图像，生成样例数据",
        "status": "只读查询机械臂和当前工作/工具坐标，不读取 VR",
        "xr": "只查看 VR 输入，不连接机械臂",
        "prepare": "只读查询机械臂，生成当前 TCP 附近的锁定配置草案",
        "dry-run": "读取 VR 与机械臂并计算目标，执行器调用为零",
        "run": "运行工具包；默认干运行",
        "gripper-startup-test": "夹爪冷启动专项测试：仅 A/B 开合夹爪，机械臂不运动",
        "cameras": "列出本机视频设备路径，不打开相机",
        "record-episodes": "左手控制D435分段录制，机械臂/夹爪只读，不执行动作",
        "left-inputs": "PICO4U左手按键回读，不连接机械臂或相机",
        "motion-inputs": "PICO4U双拨杆及左Y只读回读，不连接机械臂或相机",
        "align-episode": "离线生成图像/关节对齐、30Hz训练索引与时间质量报告，不连接设备",
    }
    sub = {}
    for name, description in descriptions.items():
        sub[name] = commands.add_parser(name, help=description, description=description)
        sub[name].add_argument("--config", default=argparse.SUPPRESS, help="配置文件")
    sub["verify"].add_argument("--report")
    sub["align-episode"].add_argument("episode", help="已结束录制的 episode 目录")
    sub["align-episode"].add_argument("--output", help="新的输出目录；默认在 episode 内创建独立目录")
    sub["align-episode"].add_argument("--camera", help="指定视角；多视角模式下指定参考相机，默认取首个已录制视角")
    sub["align-episode"].add_argument("--multiview", action="store_true", help="按参考帧匹配全部已录制相机")
    sub["align-episode"].add_argument("--max-camera-span-ms", type=float, default=18.,
                                     help="多视角训练样本的最早与最晚帧允许间隔，默认18ms")
    sub["align-episode"].add_argument("--camera-calibration", action="append", default=[], metavar="CAM=PATH",
                                     help="多视角模式下应用指定相机的实测时间标定，可重复")
    sub["align-episode"].add_argument("--fps", type=int, default=30, help="训练时间轴频率，默认30Hz")
    sub["align-episode"].add_argument("--max-state-gap-ms", type=float, default=50.)
    sub["align-episode"].add_argument("--max-image-age-ms", type=float, default=100.)
    sub["align-episode"].add_argument("--max-gripper-age-ms", type=float, default=200.)
    sub["align-episode"].add_argument("--calibration", help="经过实测填写的时间标定JSON；未提供时不认定训练可用")
    sub["align-episode"].add_argument("--max-calibration-error-ms", type=float, default=20.)
    sub["demo"].add_argument("--output", help="样例会话的父目录")
    sub["demo"].add_argument("--steps", type=int, default=240)
    sub["demo"].add_argument("--dry-run", action="store_true", help="同时验证模拟执行器调用为零")
    sub["prepare"].add_argument("--half-width-m", type=float, default=0.03)
    sub["prepare"].add_argument("--output", default=str(ROOT / "config.local.yaml"))
    sub["run"].add_argument("--enable-motion", action="store_true")
    sub["run"].add_argument("--task-menu", action="store_true",
                            help="OK确认后按0~9选择采集任务，再连接设备")
    for name in ("run", "dry-run", "record-episodes"):
        sub[name].add_argument("--task", help="采集任务名；数据写入 recording.root/任务名/MMDD/，支持中文")
        sub[name].add_argument("--camera-mode", choices=("rgb", "depth", "rgbd"),
                               help="设置启动和 VR 重连后的默认模式；左 X 可在待机时切换")
    for name in ("run", "dry-run"):
        sub[name].add_argument("--record-episodes", action="store_true", help="启用单D435及左手分段录制")
    sub["gripper-startup-test"].add_argument(
        "--enable-motion", action="store_true", help="明确允许 A/B 夹爪动作；机械臂保持禁用")
    for name in ("run", "dry-run", "xr", "gripper-startup-test", "record-episodes", "left-inputs", "motion-inputs"):
        sub[name].add_argument("--seconds", type=float, help="可选会话时限；默认持续到 Ctrl+C")
    return parser


def main(argv=None):
    parser = build_parser()
    args = parser.parse_args(argv)
    if args.command is None:
        parser.print_help()
        return
    try:
        if args.command == "align-episode":
            from .time_alignment import align_episode

            camera_calibrations = {}
            for entry in args.camera_calibration:
                camera, _, path = entry.partition("=")
                if not camera or not path or camera in camera_calibrations:
                    raise ValueError("--camera-calibration 要求 CAM=PATH，每台相机只能指定一次")
                camera_calibrations[camera] = path
            result = align_episode(args.episode, output=args.output, fps=args.fps,
                max_state_gap_ms=args.max_state_gap_ms, max_image_age_ms=args.max_image_age_ms,
                max_gripper_age_ms=args.max_gripper_age_ms, calibration=args.calibration,
                max_calibration_error_ms=args.max_calibration_error_ms, camera=args.camera,
                multiview=args.multiview, max_camera_span_ms=args.max_camera_span_ms,
                camera_calibrations=camera_calibrations)
            print(json.dumps(result, ensure_ascii=False, indent=2))
            return
        config = load_config(args.config)
        if getattr(args, "task", None) is not None:
            from .recording_paths import task_name, task_root
            config["recording"]["task_name"] = task_name(args.task)
            task_root(config["recording"]["root"], config["recording"]["task_name"])
            validate_config(config)
        if getattr(args, "record_episodes", False) or getattr(args, "camera_mode", None):
            episodes = config["recording"].setdefault("episodes", {})
            episodes["enabled"] = True
            if args.camera_mode:
                episodes["mode"] = args.camera_mode
        if getattr(args, "seconds", None) is not None and not 0 < args.seconds < float("inf"):
            raise ValueError("seconds 必须为有限正数")
        if args.command == "verify":
            raise SystemExit(verify(config, args.report))
        if args.command == "demo":
            if not 1 <= args.steps <= 100000:
                raise ValueError("steps 必须介于 1 和 100000")
            from .runtime import run_demo

            print(json.dumps(run_demo(config, args.output, args.steps, args.dry_run), ensure_ascii=False, indent=2))
        elif args.command == "status":
            status(config)
        elif args.command == "prepare":
            prepare(config, args)
        elif args.command == "xr":
            xr_inputs(args.seconds)
        elif args.command == "left-inputs":
            left_inputs(args.seconds)
        elif args.command == "motion-inputs":
            motion_inputs(config, args.seconds)
        elif args.command in ("run", "dry-run"):
            if config["control"].get("gripper_cold_start_test", False):
                raise ValueError("夹爪冷启动配置只允许 gripper-startup-test，不能用于 run/dry-run")
            from .runtime import run_live

            run_live(config, enable_motion=bool(getattr(args, "enable_motion", False)), seconds=args.seconds,
                     task_menu=bool(getattr(args, "task_menu", False)))
        elif args.command == "gripper-startup-test":
            if (config["control"].get("gripper_cold_start_test") is not True
                    or config["robot"].get("gripper_cold_start") is not True):
                raise ValueError("gripper-startup-test 要求显式启用 control.gripper_cold_start_test 和 robot.gripper_cold_start")
            validate_config(config, motion=args.enable_motion)
            from .gripper_startup import run_gripper_startup

            run_gripper_startup(config, enable_motion=args.enable_motion, seconds=args.seconds)
        elif args.command == "record-episodes":
            from .episode_runtime import run_record_only

            print(json.dumps(run_record_only(config, seconds=args.seconds), ensure_ascii=False, indent=2))
        elif args.command == "cameras":
            print("\n".join(str(p) for p in sorted(Path("/dev").glob("video*"))) or "未发现 /dev/video* 设备")
    except KeyboardInterrupt:
        parser.exit(130, "已取消。\n")
    except (ValueError, RuntimeError, TimeoutError, OSError, ImportError) as exc:
        parser.exit(1, f"错误：{exc}\n")
