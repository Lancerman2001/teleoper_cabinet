"""Interactive task selection before opening any teleoperation device."""
from copy import deepcopy
from dataclasses import dataclass

from .recording_paths import task_root


@dataclass(frozen=True)
class RecordingTask:
    number: int
    label: str
    folder: str


# This table is the single source for the displayed menu and data folders.
TASKS = (
    RecordingTask(1, "开门操作", "open_door"),
    RecordingTask(2, "关门操作", "close_door"),
    RecordingTask(3, "向左旋钮", "left_knob"),
    RecordingTask(4, "旋钮左回正", "left2center"),
    RecordingTask(5, "向右旋钮", "right_knob"),
    RecordingTask(6, "旋钮右回正", "right2center"),
    RecordingTask(7, "向上合闸", "up2close"),
    RecordingTask(8, "向下拉闸", "down2open"),
    RecordingTask(9, "按按钮", "button"),
    RecordingTask(0, "其他", "default"),
)


def select_recording_task(config):
    print("请选择你要执行的任务：", flush=True)
    for task in TASKS:
        print(f"{task.number}、{task.label}", flush=True)
    try:
        answer = input("请输入任务编号（0~9）：").strip()
    except EOFError:
        raise RuntimeError("未收到任务编号，已退出。") from None
    selected = next((task for task in TASKS if answer == str(task.number)), None)
    if selected is None:
        raise RuntimeError("任务编号无效：只能输入0~9的单个数字，已退出。")
    destination = task_root(config["recording"]["root"], selected.folder)
    chosen = deepcopy(config)
    chosen["recording"].update(task_name=selected.folder, task_label=selected.label,
                               task_number=selected.number)
    print(f"已选择：{selected.number}、{selected.label}", flush=True)
    print(f"本次任务根目录：{destination}（会话按北京时间 MMDD 归档）", flush=True)
    return chosen
