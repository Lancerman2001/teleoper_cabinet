# PICO4U 遥操作与 RealSense 记录

[English](README.md) | 简体中文

**v1.1.2 默认从机械臂当前姿态进入遥操作。** 支持六轴 RealMan 机械臂遥操作、摇杆精调、夹爪控制，以及 RealSense 多相机 RGB 和深度采集。下载需要该私有仓库的访问权限。

## 版本与下载

| 版本 | 下载 | 说明 |
|---|---|---|
| **v1.1.2 — 最新正式版** | [源码 ZIP](https://github.com/Lancerman2001/teleoper_cabinet/archive/refs/tags/v1.1.2.zip) · [发布页](https://github.com/Lancerman2001/teleoper_cabinet/releases/tag/v1.1.2) | 从当前姿态启动，左 Grip 手动回位 |
| v1.1.1 — 上一正式版 | [源码 ZIP](https://github.com/Lancerman2001/teleoper_cabinet/archive/refs/tags/v1.1.1.zip) · [发布页](https://github.com/Lancerman2001/teleoper_cabinet/releases/tag/v1.1.1) | 多相机 RGB＋深度、日期归档、单按回位、双 RGB 离线转换 |
| v1.1.0 | [源码 ZIP](https://github.com/Lancerman2001/teleoper_cabinet/archive/refs/tags/v1.1.0.zip) · [发布页](https://github.com/Lancerman2001/teleoper_cabinet/releases/tag/v1.1.0) | 1108操作流程、启动定位与相机预热、按任务采集、摇杆控制、无限时及可选60秒配置 |
| v1.0.1 — 上一稳定版 | [源码 ZIP](https://github.com/Lancerman2001/teleoper_cabinet/releases/download/v1.0.1/teleoper_cabinet-1.0.1.zip) · [发布页](https://github.com/Lancerman2001/teleoper_cabinet/releases/tag/v1.0.1) | 已确认的速度档、连续世界Z、反向J6映射 |
| v1.0.0 | [原始源码](https://github.com/Lancerman2001/teleoper_cabinet/releases/download/v1.0.0/teleoper_cabinet-1.0.0.zip) · [发布页](https://github.com/Lancerman2001/teleoper_cabinet/releases/tag/v1.0.0) | 最初发布的基线版本 |

v1.0.1 和 v1.0.0 的历史标签及下载保持不变。依赖安装见[环境说明](docs/ENVIRONMENT-ZH.md)，部署边界与检查见[验证说明](docs/VALIDATION-ZH.md)。

## v1.1.2 操作说明

默认全功能入口使用无限时配置；可选的60秒配置会在运动、暂停和模式切换期间共用同一时长预算。

仓库中的 YAML 是通用模板。连接真机前，请复制配置并填写本地控制器地址和工作空间，核对工具及各轴方向，设置初始关节位置及相机序列号。模板使用仅供文档示例的 192.0.2.1，不填写相机序列号，现场确认项保持关闭。完成现场设置并检查实体急停前，不要启用机械臂运动。

## 本地配置

复制配置，并将单次运行配置指向本地恢复配置：

~~~bash
cp toolkit/config.full-function.unlimited.yaml toolkit/config.full-function.unlimited.local.yaml
cp toolkit/config.full-function.60s.yaml toolkit/config.full-function.60s.local.yaml
cp toolkit/config.normal-restore.yaml toolkit/config.normal-restore.local.yaml
~~~

编辑本地 YAML 以匹配部署环境。在全功能配置中，将 `control.one_shot_restore_config` 设为 `config.normal-restore.local.yaml`。在 `recording.episodes.cameras` 下填写末端 `cam1` 和固定 `cam2` 的实际序列号。配置两台后，启动默认选择两台，可用 `--cam1` 或 `--cam2` 单选。Git 会忽略本地配置文件。

先生成并校验一次性配置，此步骤不会连接设备；随后启动无限时配置：

~~~bash
./full_test.sh --template "$PWD/toolkit/config.full-function.unlimited.local.yaml" --prepare-only
./full_test.sh --template "$PWD/toolkit/config.full-function.unlimited.local.yaml"
~~~

需要60秒运动预算时，使用：

~~~bash
./full_test.sh --template "$PWD/toolkit/config.full-function.60s.local.yaml"
~~~

在终端确认后，从 0 到 9 选择任务。相机预热两秒后，程序读取最新关节反馈，从机械臂当前姿态进入待机。录制器丢弃预热图像。按一下左 Grip 可按配置速度回到指定初态，发布模板中的速度是 5%。可选的 60 秒运动预算从首次人工接合开始计算。

升级时，如果沿用已有的本地配置，将 `control.initial_position.move_on_startup` 设为 `false` 即可从当前姿态启动。如果 `initial_position.enabled` 为 `true` 且配置缺少 `move_on_startup`，程序仍会在启动时自动回位。

## 手柄映射

| 输入 | 功能 |
|---|---|
| 右 Trigger | 粗定位会话对齐；操作前先松开右 Grip |
| 右 Grip | 按住允许机械臂运动；松开后请求停止 |
| 右 A / B | 打开 / 闭合夹爪；启动夹爪提示时也可按 A 处理 |
| 左 Y | 停止并将摇杆回中后，切换粗定位 / 摇杆模式 |
| 右摇杆上 / 下 | 摇杆模式下 Arm_Tip +Z / -Z |
| 右摇杆左 / 右 | J6 旋转；须在部署现场确认方向 |
| 左摇杆上 / 下 | World +Z / -Z |
| 左摇杆左 / 右 | Tool Y 方向 |
| 左 Trigger | 开始一段录制；再次按下后停止、保存并退出 |
| 左 X | 待机时按 RGB＋深度 → RGB → 深度 → RGB＋深度 循环 |
| 左 Grip | 点按一次，停稳后自动返回设置的初始位置 |

摇杆模式下，每只摇杆最多选择一个轴；左右摇杆可以组合。粗定位速度上限为60 mm/s、18 deg/s；摇杆平移指令上限为 320 mm/s，J6 为 120 deg/s。实际跟随速度取决于控制器反馈。松开 Grip 的常规停止确认仍启用。

## 录制与离线工具

按会话开始时的北京时间归档到 `<recording.root>/<任务>/MMDD/session-*/`。全功能配置默认各路 RGB 和深度均为 640×480、30 Hz。双相机模式分别保存 `rgb_cam1/`、`depth_cam1/`、`rgb_cam2/`、`depth_cam2/`。只有操作者按下左 Trigger 后才开始正式录制；录制前的关节状态不会写入 episode。会话包含元数据和事件；每段操作保存 episode 元数据、状态及所选图像流。

对已有 episode 做时间对齐，或生成回看视频：

~~~bash
./teleop.sh align-episode /path/to/session/episodes/episode --multiview
./make_review_video.sh /path/to/session/episodes/episode
~~~

已完成的双 RGB 开门录制可在装有 LeRobot 0.7.0 的独立 Python 环境转换为 15 Hz 数据集。当前固定夹爪方案输出六轴实测状态和六轴目标。用 `--date MMDD` 选日期，用 `--trim-start-s` 裁切单条录制。

~~~bash
PYTHONPATH="$PWD/toolkit" python -m teleop_toolkit.lerobot_export /path/to/open_door /path/to/new_dataset
~~~

部署前运行离线验证。

~~~bash
./teleop.sh verify --report /tmp/teleop-1.1.2-verification.json
~~~

离线自检不能验证实体停机性能、工作空间安全，也不能验证头显与机械臂通信。部署前请阅读[验证说明](docs/VALIDATION-ZH.md)。
