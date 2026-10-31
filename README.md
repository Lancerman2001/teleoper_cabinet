# PICO4U / RealMan 遥操作与 D435 分段录制

面向 PICO4U、RealMan RML63III-6FB 与单台 RealSense D435 的增量遥操作工具包。输入沿用 XRoboToolkit，机械臂使用厂家 SDK；相机采集、图像编码与分段写盘在独立进程中执行。

本仓库保存当前源码、离线回归、配置样例与安装说明。运行数据、现场配置、日志、检查点、SDK二进制和模型资产不随源码分发。

## 当前状态

- 右手 Trigger 对齐、Grip 相对接合／释放停止，A/B独立夹爪。
- 单 D435 可选 RGB、原始深度或双流；各模式都记录六关节实测角度、增量、时间戳、TCP及夹爪反馈。
- PICO4U左手录制键已接入现有SDK接口；物理逐键和VR退出／重连流程仍待验收。
- 停止链软件已修复并有回归覆盖，物理停止超调仍待复测；提速候选未启用。
- 默认样例的现场确认均为false，工作空间未配置，真实运动启动会被拒绝。

验证范围与已知限制见 [验证记录](docs/VALIDATION.md)。安装及XR SDK固定版本见 [环境说明](docs/ENVIRONMENT.md)。

## 安装与离线检查

目标环境是 Ubuntu 22.04、Linux x86_64、Python 3.10。先按环境说明安装Python依赖、XR Python绑定及其原生库；PC Service和PICO端应用单独安装。

启动器默认使用本仓库的 `.venv`。已有隔离环境可显式指定：

```bash
export TELEOP_ENV_PREFIX=/path/to/python310/environment
export TELEOP_XR_LIB=/path/to/XRoboToolkit-PC-Service-Pybind/lib
./teleop.sh --help
./teleop.sh verify
./teleop.sh demo --dry-run --output ./datasets/demo
```

`verify`、`demo`及帮助入口不会初始化硬件。完整回归需要依赖导入成功，包括厂家算法库和XR绑定；其中设备通信使用假设备。新机器的完整安装未在本仓库中自动执行或验收。

## 配置自己的设备

样例IP `192.0.2.1` 仅是文档占位地址。先复制到被Git忽略的本地配置，再填写自己的控制器地址：

```bash
cp toolkit/config.recording-d435.yaml toolkit/config.recording-d435.local.yaml
# 编辑本地文件的 robot.ip；确认相机和数据目录。
./record_d435.sh --config "$PWD/toolkit/config.recording-d435.local.yaml"
```

该入口只读取机械臂与夹爪反馈；不调用运动、夹爪动作、回零或停止接口。正式录制等待左Grip。普通遥操作的现场确认、坐标核对、工作空间和真实停止验证需另行完成。

## 左手录制映射

| PICO4U左手输入 | 行为 |
|---|---|
| Grip按一下 | 开始新段，所选流连续出帧后进入录制 |
| Trigger按一下 | 结束并保存当前段 |
| X按一下 | 仅待机：RGB → 深度 → RGB＋深度 → RGB |
| Y、摇杆、左手位姿 | 预留，不控制机械臂 |

默认RGB。可观察的新VR输入连接恢复RGB，再松开所有左键后开始操作。普通保存保留同一连接内的选择。初始化、录制、保存时锁定模式，冲突输入不排队。

当前SDK未暴露真实VR连接ID：使用时间戳推进、1000ms停更及确认的时序重启判断输入代次。时间戳连续的极短重连或持续后台Tracking可能无法识别。录制中断流时，旧段收尾为incomplete；保存期间重连则等旧段保存完成再恢复RGB。右Trigger仍只负责遥操作坐标对齐。

已有遥操作／录制进程退出后，可单独检查输入及连接代次：

```bash
./teleop.sh left-inputs --seconds 60
```

只运行一个XR反馈客户端，避免占用现有反馈流。

## 数据结构

每个会话在 `datasets/` 下保留审计记录，正式分段位于会话的 `episodes/episode-*/`：

- `rgb/*.jpg`：彩色JPEG。
- `depth/*.png`：原始16位Z16深度，深度尺度另存。
- `states.jsonl`：六轴绝对角度、相邻有效反馈增量、相对首样本增量、采样间隔、TCP、夹爪及可用VR输入。
- `frames.jsonl`：有序帧索引、原始SDK时间域／元数据、PC时间和估计状态配对。
- `events.jsonl`、`episode.json`：按键、连接代次、实际流配置／标定参数、完成状态及质量诊断。

角度与增量单位为度，采样间隔为秒。首样本增量为null；缺口、时间回退或关节跳变会重新建立相邻增量基线。实测增量与目标命令分开记录。

时间配对是PC时钟上的估计，未完成物理时空标定，不宣称硬件同步。`data_complete`表示文件／样本完整性，不代表示教质量或物理同步验收。MP4导出、多相机、网络视频推送和ZED深度尚未实现。

## 夹爪专项与依赖归属

`gripper_ab.sh`是独立A/B夹爪冷启动专项；真实夹爪动作需要本地现场确认及显式启用。它不执行机械臂目标。先查 `./gripper_ab.sh --help`，不要将他人的现场配置当作当前设备已确认。

第三方组件来源及许可说明见 [THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md)。本仓库未擅自为整个项目添加开源许可证。
