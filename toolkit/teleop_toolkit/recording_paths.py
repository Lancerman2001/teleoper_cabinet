"""Task folders shared by configuration, launchers and session recording."""
from pathlib import Path
import re
from zoneinfo import ZoneInfo


RECORDING_TIMEZONE = ZoneInfo("Asia/Shanghai")


def task_name(value):
    if not isinstance(value, str) or re.fullmatch(r"[\w-]{1,64}", value) is None:
        raise ValueError("任务名只允许中文、字母、数字、下划线和短横线，长度为1~64个字符")
    return value


def task_root(root, name=None):
    base = Path(root).expanduser().resolve()
    if name is None:
        return base
    target = base / task_name(name)
    if target.is_symlink():
        raise ValueError("任务目录不能是符号链接，请换一个任务名")
    if target.exists() and not target.is_dir():
        raise ValueError("任务路径已被文件占用，请换一个任务名")
    return target


def task_day_root(root, day):
    target = root / day.strftime("%m%d")
    if target.is_symlink() or (target.exists() and not target.is_dir()):
        raise ValueError(f"日期路径必须是实体目录：{target}")
    return target
