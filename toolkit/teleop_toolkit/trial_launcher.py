"""Create a fresh full-function trial without reusing one-shot authority."""
from __future__ import annotations

import argparse
from datetime import datetime
import fcntl
from pathlib import Path
import sys
import uuid

import yaml

from .camera_profiles import CAMERA_IDS
from .config import load_config, validate_config
from .recording_paths import task_name as validate_task_name, task_root


ROOT = Path(__file__).resolve().parents[1]
DEFAULT_TEMPLATE = ROOT / 'config.full-function.template.yaml'
DEFAULT_OUTPUT_DIR = ROOT / 'runs'


def prepare_full_function_profile(template_path, output_dir, *, task_name=None, camera_ids=()):
    """Validate the template as supplied and write an exclusive, unique copy.

    Confirmation fields and all motion limits are preserved. Consumed markers
    of old profiles are history, so none are read, removed, or overwritten.
    """
    template = Path(template_path).expanduser().resolve()
    config = load_config(template)
    episodes = config['recording'].get('episodes', {})
    if camera_ids:
        cameras = episodes.get('cameras', {})
        missing = [camera for camera in camera_ids if camera not in cameras]
        if missing:
            raise ValueError(f'未配置相机序列号：{", ".join(missing)}')
        episodes['cameras'] = {camera: cameras[camera] for camera in camera_ids}
    if task_name is not None:
        config['recording']['task_name'] = validate_task_name(task_name)
        task_root(config['recording']['root'], task_name)
    validate_config(config, motion=True)
    control, recording = config['control'], config['recording']
    required = (control.get('arm_enabled') is True,
                control.get('gripper_enabled') is True,
                control.get('fine', {}).get('enabled') is True,
                recording.get('episodes', {}).get('enabled') is True,
                control.get('one_shot_free_workspace') is True,
                control.get('trial_mode') is True)
    if not all(required):
        raise ValueError('全功能模板必须启用机械臂、夹爪、精调、分段录像和单次试验模式')
    restore = Path(control['one_shot_restore_config']).expanduser()
    restore = (template.parent / restore if not restore.is_absolute() else restore).resolve()
    if restore == template:
        raise ValueError('单次试验模板不能同时作为普通恢复配置')
    normal = load_config(restore)
    if normal['control'].get('one_shot_free_workspace', False):
        raise ValueError('普通恢复配置不能是单次试验配置')
    control['one_shot_restore_config'] = str(restore)
    config.pop('_config_path', None)
    destination = Path(output_dir).expanduser().resolve()
    destination.mkdir(parents=True, exist_ok=True)
    name = ('config.full-function-run-' + datetime.now().strftime('%Y%m%dT%H%M%S%f')
            + '-' + uuid.uuid4().hex[:8] + '.yaml')
    profile = destination / name
    with profile.open('x', encoding='utf-8') as stream:
        yaml.safe_dump(config, stream, allow_unicode=True, sort_keys=False)
    return profile


def main(argv=None):
    parser = argparse.ArgumentParser(description='生成新的全功能单次配置，并保留OK确认（不区分大小写）',
                                     allow_abbrev=False)
    parser.add_argument('--prepare-only', action='store_true', help='仅生成和校验配置，不连接设备或启动控制')
    parser.add_argument('--template', default=str(DEFAULT_TEMPLATE))
    parser.add_argument('--output-dir', default=str(DEFAULT_OUTPUT_DIR))
    parser.add_argument('--task', help='采集任务名；数据写入 recording.root/任务名/MMDD/，未指定时沿用模板')
    parser.add_argument('--task-menu', action='store_true', help='输入OK后显示0~9任务菜单，再启动遥操作')
    for camera in CAMERA_IDS:
        parser.add_argument(f'--{camera}', action='store_true',
                            help=f'选择 {camera}，可组合。不指定时采集配置中的所有相机')
    args = parser.parse_args(argv)
    camera_ids = tuple(camera for camera in CAMERA_IDS if getattr(args, camera))
    try:
        output = Path(args.output_dir).expanduser().resolve()
        output.mkdir(parents=True, exist_ok=True)
        # The descriptor remains open throughout the CLI session. An old lock
        # file is harmless; the kernel releases the lock when the process ends.
        with (output / '.full-function-launch.lock').open('a', encoding='utf-8') as lock:
            try:
                fcntl.flock(lock.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
            except BlockingIOError:
                raise RuntimeError('已有通过此入口启动的测试正在运行，请先在原终端正常结束') from None
            profile = prepare_full_function_profile(args.template, output, task_name=args.task,
                                                    camera_ids=camera_ids)
            config = load_config(profile)
            print(f'本次全功能单次配置：{profile}', flush=True)
            print(f'速度及角速度配置模板：{Path(args.template).expanduser().resolve()}', flush=True)
            print('机械臂、夹爪A/B、拨杆精调和左手分段录像均启用；录像初始待机模式='
                  + config['recording']['episodes'].get('mode', 'rgb'), flush=True)
            recording = config['recording']
            cameras = recording['episodes'].get('cameras', {})
            if cameras:
                print('本次采集相机：' + '，'.join(f'{camera}={serial}' for camera, serial in cameras.items()), flush=True)
            if args.task_menu and not args.prepare_only:
                print('输入OK后选择采集任务；会话保存到所选任务下的北京时间 MMDD 目录。', flush=True)
            else:
                print(f"采集任务：{recording.get('task_name', '未指定')}；任务根目录："
                      f"{task_root(recording['root'], recording.get('task_name'))}", flush=True)
            print('采集需手动开始：左Trigger按一下开始、再按一下结束保存并退出；左X待机循环切换 RGB＋深度 / RGB / 深度。', flush=True)
            initial = config['control'].get('initial_position', {})
            if initial.get('enabled') and initial.get('return_on_left_grip'):
                print('松开右手按键、摇杆回中，按一下左Grip，机械臂停稳后自动回初始位置。', flush=True)
            if initial.get('enabled') and initial.get('move_on_startup', True):
                print(f"选定任务后自动MoveJ到 {initial['joint_deg']}°，速度{initial.get('speed_percent', 5)}%；"
                      f"相机预热{recording['episodes'].get('prewarm_s', 2):g}秒，期间不录制。", flush=True)
            elif recording['episodes'].get('prewarm', False):
                print(f"相机预热{recording['episodes'].get('prewarm_s', 2):g}秒后，从机械臂当前姿态进入遥操作待机。", flush=True)
            if config['control'].get('gripper_startup_in_teleop', False):
                print('夹爪准备已整合：已就绪直接进入；未初始化时在本程序按A处理，准备期间不开放机械臂运动。', flush=True)
            if config['control'].get('unlimited_motion_budget', False):
                print('本轮运动总时长不限，结束时松开Grip并等停稳后按Ctrl+C；输入失效、限位和停稳保护继续生效。', flush=True)
            else:
                print(f"首次运动起预算{config['control'].get('motion_budget_s', 10)}秒（含停顿）。", flush=True)
            safety, fine = config['safety'], config['control']['fine']
            if config['control'].get('speed_experiment', False):
                if config['control'].get('verify_stop_before_speedup', False):
                    print('下列为配置的高档上限，须先通过本轮低速松Grip试停才生效。', flush=True)
                else:
                    print('启动试停已取消；完成对齐后按右Grip直接使用下列配置速度。', flush=True)
            print(f"粗定位上限：{safety['max_linear_speed_m_s']*1000:g}mm/s、"
                  f"{safety['max_angular_speed_deg_s']:g}°/s；精调上限："
                  f"{fine.get('linear_speed_m_s', .005)*1000:g}mm/s、"
                  f"J6 {fine.get('j6_speed_deg_s', 3.):g}°/s。", flush=True)
            print('按左实体Y切精调，按住右侧Grip后拨杆。', flush=True)
            if args.prepare_only:
                print('仅准备完成；未连接设备、未输入OK、未领取单次配置。', flush=True)
                return 0
            from . import cli
            live_args = ['--config', str(profile), 'run', '--enable-motion']
            if args.task_menu:
                live_args.append('--task-menu')
            result = cli.main(live_args)
            return result if isinstance(result, int) else 0
    except KeyboardInterrupt:
        print('已取消。', file=sys.stderr)
        return 130
    except (OSError, ValueError, RuntimeError) as exc:
        print(f'错误：{exc}', file=sys.stderr)
        return 1


if __name__ == '__main__':
    raise SystemExit(main())
