# PICO4U 遥操作与 RealSense 记录

[English](README.md) | 简体中文

**当前检出的是 v1.1.0-preview.1，不是稳定分支。** 稳定版仍推荐 v1.0.1。以下通用安装与原有功能沿用稳定版说明；本检出新增停止键，操作前先读 [预览版指南](docs/PREVIEW-1.1.0-ZH.md)。

文档默认使用英文，简体中文对应版本统一采用 `-ZH.md` 后缀，并在每页顶部提供语言切换链接。

本项目为六轴 RealMan 机械臂提供相对笛卡尔遥操作、可选的摇杆精调、独立夹爪指令，以及单台 RealSense D435/D435i 的本地记录。右手柄控制机器人；左手柄选择控制模式，并将 RGB、深度或双流图像与实测关节状态一同记录。

## 版本与下载

**推荐稳定版：[v1.0.1](https://github.com/Lancerman2001/teleoper_cabinet/releases/tag/v1.0.1)**。默认 `main` 分支保留 v1.0.1 功能代码，本页仍以它的安装和操作为主。[Latest 发布页](https://github.com/Lancerman2001/teleoper_cabinet/releases/latest) 指向 **v1.1.0-preview.1 预览版**，尚待实机验证。下载需要私有仓库访问权限。

| 版本 | 下载 | 更新内容 |
|---|---|---|
| **v1.0.1 — 推荐稳定版** | [源码 ZIP](https://github.com/Lancerman2001/teleoper_cabinet/releases/download/v1.0.1/teleoper_cabinet-1.0.1.zip) | 确认后的速度档、连续世界Z、J6反向映射、无限时及60秒入口 |
| **v1.1.0-preview.1 — Preview · Latest** | [预览源码 ZIP](https://github.com/Lancerman2001/teleoper_cabinet/releases/download/v1.1.0-preview.1/teleoper_cabinet-1.1.0-preview.1.zip) · [发布说明](https://github.com/Lancerman2001/teleoper_cabinet/releases/tag/v1.1.0-preview.1) | 停止键、独立 J4 小步回退、震动接收源码；实机与 APK 验证待完成 |
| v1.0.0 | [原版源码 ZIP](https://github.com/Lancerman2001/teleoper_cabinet/releases/download/v1.0.0/teleoper_cabinet-1.0.0.zip) · [发布页](https://github.com/Lancerman2001/teleoper_cabinet/releases/tag/v1.0.0) | 保留原有提交对应的已发布基线 |

预览功能位于独立的 [preview/1.1.0 分支](https://github.com/Lancerman2001/teleoper_cabinet/tree/preview/1.1.0)，[功能及验证边界](https://github.com/Lancerman2001/teleoper_cabinet/blob/preview/1.1.0/docs/PREVIEW-1.1.0-ZH.md) 单独说明。为实现“Preview 标题＋Latest”，GitHub 的原生 prerelease 标志关闭，产品状态仍为预览版；正式 v1.1.0 尚未发布。
正式源码包默认**不限制总运动时长**，同时保留可选的60秒配置。此前较早的v1.0.1快照归档为 [v1.0.1-preview.1](https://github.com/Lancerman2001/teleoper_cabinet/releases/tag/v1.0.1-preview.1)，v1.0.0保持不变。

详细更新及验证范围见 [CHANGELOG-ZH.md](CHANGELOG-ZH.md)。版本标签固定对应源码快照；main 的功能代码目前保留稳定版。

## 环境要求与安装

支持的部署目标为 **Ubuntu 22.04、Linux x86_64 和 CPython 3.10**。原生 SDK 必须与 Python ABI 和操作系统匹配。外部 PC Service 和头显应用需要单独安装。

| 层次 | 要求 |
|---|---|
| 系统 | Git、支持 C++17 的编译器、CMake 3.14 或更新版本、Python 开发头文件与 `venv`、libusb、libudev |
| Python 运行时 | NumPy 2.2.6、PyYAML 6.0.3、Pillow 12.3.0、`robotic-arm` 1.1.6 |
| 图像编码 | `opencv-python-headless` 4.12.0.88 |
| XR 输入 | 根据 [ENVIRONMENT-ZH.md](docs/ENVIRONMENT-ZH.md) 中的固定源码构建 XRoboToolkit 原生客户端与 Python 绑定 |
| 相机 | `pyrealsense2` 2.59.1.11053，使用与平台对应、包含哈希校验的 wheel 依赖规格 |
| 外部应用 | 兼容的 XRoboToolkit PC Service 和 PICO 客户端；需要联合验证版本组合 |
| 硬件 | 受支持的 RealMan 控制器、PICO4U，以及可选的 D435/D435i；相机需使用 USB 3 并具备设备访问权限 |

在未激活 ROS 或 Conda 环境的新终端中，克隆本仓库并进入仓库根目录，然后安装：

```bash
sudo apt update
sudo apt install -y git build-essential cmake python3.10 python3.10-venv python3.10-dev libusb-1.0-0 libudev1

/usr/bin/python3.10 -m venv .venv
source .venv/bin/activate
python -m pip install -r toolkit/requirements-build.txt
python -m pip install -r requirements.txt
```

接着[构建 XR 原生客户端与绑定](docs/ENVIRONMENT-ZH.md)，并单独安装 RealSense wheel：

```bash
python -m pip install --require-hashes --no-deps -r toolkit/requirements-realsense.txt
```

RealSense 哈希仅适用于 CPython 3.10 Linux x86_64 wheel。其他平台需要使用各自经过核验的 wheel 和哈希。Python 包导入成功，不代表 USB 权限、相机、PC Service 或机械臂通信已经可用。

本仓库不包含虚拟环境、SDK 二进制、PC Service 安装器、头显安装包、现场配置或标定数据。详细的源码构建步骤、解释器覆盖方式和 USB 设置见 [ENVIRONMENT-ZH.md](docs/ENVIRONMENT-ZH.md)。

## 部署边界

本项目是本地机器人控制工具，不是 Web 应用，也不是经过身份认证的远程控制服务。它不提供用户账号、认证网关或面向互联网的控制 API。应将机械臂控制器和 XR 传输部署在受控网络中；不要将厂商服务暴露到公网，也不要把可信本地连接理解为已经提供身份认证。

发布配置使用仅用于文档示例的地址，不包含相机标识，且**现场设置尚未确认**。真实运动需要本地配置、`--enable-motion`，以及在终端输入不区分大小写的 **`OK`** 确认。启动器不会自动输入确认，也不会在开机时启动运动。只读命令仍可能连接真实硬件；它们与下文的离线命令不同。

本软件不是经过认证的安全系统。软件限制、SDK 成功返回以及虚拟测试，均不能证明物理停止性能、避障能力或工作空间安全。启用运动之前，必须在部署现场核对物理急停、坐标方向、工具设置和停止响应。

## 离线验证

以下命令不会连接真实硬件：

```bash
python -m pip check
./teleop.sh --help
./teleop.sh verify --report /tmp/teleop-verification.json
./teleop.sh demo --dry-run --output /tmp/teleop-demo
./run_in_env.sh python -c 'import pyrealsense2'
```

`verify` 运行模拟设备和 SDK 边界测试。`demo --dry-run` 使用合成输入与图像，并要求执行器发送次数为零。它不验证实际 VR、相机或机械臂链路。验证范围和部署检查见 [VALIDATION-ZH.md](docs/VALIDATION-ZH.md)。

## 本地配置

填写任何现场信息之前，先复制模板。以 `.local.yaml` 结尾的文件已被 Git 排除。

```bash
cp toolkit/config.yaml toolkit/config.local.yaml
cp toolkit/config.normal-restore.yaml toolkit/config.normal-restore.local.yaml
cp toolkit/config.full-function.template.yaml toolkit/config.full-function.local.yaml
cp toolkit/config.full-function.unlimited.yaml toolkit/config.full-function.unlimited.local.yaml
cp toolkit/config.full-function.60s.yaml toolkit/config.full-function.60s.local.yaml
cp toolkit/config.gripper-startup-ab.yaml toolkit/config.gripper-startup-ab.local.yaml
cp toolkit/config.recording-d435.yaml toolkit/config.recording-d435.local.yaml
```

| 模板 | 用途 |
|---|---|
| `config.yaml` | 通用控制配置；现场检查完成之前会拒绝启用运动 |
| `config.normal-restore.yaml` | 全功能本地配置所引用的非单次恢复配置 |
| `config.full-function.template.yaml` | 默认全功能配置，不限制总运动时长 |
| `config.full-function.unlimited.yaml` | 明确的无限时入口，保留相同启动和停止检查 |
| `config.full-function.60s.yaml` | 控制参数相同，首次Grip运动起计60秒，包含暂停 |
| `config.gripper-startup-ab.yaml` | 仅夹爪冷启动流程；全程禁用机械臂控制 |
| `config.recording-d435.yaml` | 相机记录与机械臂只读反馈 |

编辑准备使用的每一份本地配置：

- 根据部署现场填写 `robot.ip`、端口、型号、输出目录和可选的相机串号。相对记录路径以配置文件所在目录为基准解析。
- 将全功能配置的 `control.one_shot_restore_config` 设置为非单次本地恢复配置。模板提供的相对文件名为同目录下的 `config.normal-restore.local.yaml`。
- 核对当前工作坐标系、工具坐标系和控制器限位。通过只读输入检查确认手柄轴，再以低速核对机械臂的实际运动方向。
- 完成物理急停检查后才能设置 `safety.emergency_stop_confirmed`。各坐标轴确认字段也只能在相应检查完成后设置。
- 通用配置在机械臂运动之前，还需要经过核验的有限笛卡尔工作空间。全功能试验明确不设置笛卡尔工作空间盒，且不限制运动总时长；关节、跟踪、输入和停止检查仍然生效。只有在评估实际操作区域及这些设置之后，才能使用该试验配置。

不要仅为消除校验错误而打开确认标志。发布模板在完成配置之前，会有意拒绝真实运动校验。

## 运行系统

### 1. 连接与检查

启动兼容的 PC Service，连接 PICO 应用并启用输入发送。确认计算机能够访问机械臂控制器。同一时间只运行一个 XR 反馈客户端。

```bash
# Robot and gripper feedback only; no VR input or actuator writes.
./teleop.sh --config "$PWD/toolkit/config.local.yaml" status

# Controller inputs only; no robot or camera connection.
./teleop.sh --config "$PWD/toolkit/config.full-function.local.yaml" motion-inputs --seconds 30

# Robot and VR feedback with target calculation; no actuator writes.
./teleop.sh --config "$PWD/toolkit/config.local.yaml" dry-run
```

最后一条命令会连接真实设备。硬件不可用时应使用 `demo`，而不是 `dry-run`。

### 2. 按需初始化夹爪

全功能模板启用了 `control.gripper_startup_in_teleop`，可以在同一次遥操作、同一个 VR 连接内完成夹爪准备。反馈已就绪时自动通过；否则按提示重新按 A。若第一次 A 仅恢复 12 V，需要松开后再次按 A 才会初始化／打开。就绪前 B 无效，此阶段不发送机械臂目标，也不会在没有 A 按键操作时自动供电或驱动夹爪。

独立的仅夹爪入口仍可用于排查。编辑其被 Git 忽略的本地配置，填写控制器地址，并在实体检查完成后确认急停。保留 `control.arm_enabled: false`，确保夹爪行程范围无障碍。

```bash
./gripper_ab.sh --config "$PWD/toolkit/config.gripper-startup-ab.local.yaml" --enable-motion
```

输入 `OK`，松开 A/B 并等待新鲜输入。A 可以恢复工具供电，或初始化／打开夹爪；确认就绪反馈之前，B 不会生效。如果 A 仅恢复了 12 V，在程序提示需要初始化后，再按一次 A。请求处理中不会排队接收新请求。此流程不发送机械臂目标、对齐、回零或机械臂停止指令。

### 3. 启动全功能遥操作

完成本地检查后执行：

```bash
# Validate and create a fresh profile without starting device IO.
./full_test.sh --template "$PWD/toolkit/config.full-function.local.yaml" --prepare-only

# Create another fresh profile, then wait for the operator's OK confirmation.
./full_test.sh --template "$PWD/toolkit/config.full-function.local.yaml"
```

`--prepare-only` 使用相同的真实运动配置校验，因此同样要求完成现场确认。它不会初始化硬件，也不会消费该配置。

完成对应本地配置后，可选择以下入口。`full_test.sh` 默认使用无限时模板。入口不会自动选择或确认本地配置，需要按示例显式传入路径。

```bash
# Unlimited total duration; startup admission and stop protections remain enabled.
./teleop_unlimited.sh --template "$PWD/toolkit/config.full-function.unlimited.local.yaml" --prepare-only
./teleop_unlimited.sh --template "$PWD/toolkit/config.full-function.unlimited.local.yaml"

# Optional 60-second motion budget, including pauses and mode switches.
./teleop_60s.sh --template "$PWD/toolkit/config.full-function.60s.local.yaml"
```

每次运行都会在 `toolkit/runs/` 下创建唯一配置，并在 `logs/` 下保存终端日志。单次消费标记用于防止复用已领取的配置。配置与其消费标记应成对保留；需要新一轮运行时重新执行启动器，不要删除标记。通过相同输出目录并发启动的进程会被进程锁拒绝。

按提示松开全部控制键。粗定位模式下，按下并松开右 Trigger 完成对齐，然后按住右手**侧面的 Grip 握持键**运动。前方 Trigger 不是运动许可键。结束会话时，松开右 Grip、等待停止确认，再按 Ctrl+C。若出现反馈、停止或 SDK 错误，应先停止并排查，再恢复操作。

通用控制的直接入口仍然可用：

```bash
./teleop.sh --config "$PWD/toolkit/config.local.yaml" run --enable-motion
```

该入口使用对应本地配置中的功能和时长预算，不会自动启用全功能试验。

## 手柄按键映射

| 输入 | 功能 |
|---|---|
| 右 Trigger | 运动中／Grip握住／停止中：停止并锁定；空闲未锁定：对齐；锁定后：通过明确松开与停稳门禁才可复位 |
| 左摇杆按下 | 停止、确认停稳并保存退出；属于软件停止，不是硬件急停 |
| 右摇杆按下 | 只在独立腕部实验中准备回退；随后新按住Grip才执行 |
| 按住右侧 Grip | 提供运动许可；粗定位跟随手部相对位姿，精调跟随摇杆输入 |
| 松开右 Grip | 停止机械臂，并结束当前运动段 |
| 右 A / B | 打开／闭合夹爪；新鲜输入就绪后，不依赖对齐或 Grip |
| 左实体 Y | 在 Grip 和 Trigger 松开、双杆回中且停止门禁已解除时，切换粗定位／精调 |
| 精调时右杆左／右 | J6 负向／正向；顺逆时针以实际操作视角核对 |
| 精调时右杆上／下 | 当前 Arm_Tip +Z / -Z |
| 精调时左杆左／右 | 按模板中的符号约定，对应当前 Arm_Tip -Y / +Y；需要现场核对 |
| 精调时左杆上／下 | World +Z / -Z，转换到当前工作坐标系 |
| 左 Grip | 空闲时持续长按 1 秒，保持输入新鲜，再松开全部左手控制键开始分段 |
| 左 Trigger | 结束并保存当前分段 |
| 左 X | 空闲时循环切换 RGB -> 深度 -> RGB＋深度 -> RGB |

精调模式每帧按**每只摇杆分别**选择 X/Y 中绝对值最大的分量。绝对值完全相等时保留上一通道。两只摇杆可以各贡献一个分量；合成平移向量统一受一个总模长限制。仅输入右杆 X 时，通过 FK 检查后只改变 J6。旋转与平移组合输入时使用一个统一 IK 规划，其他关节也可能运动。精调不会把手部位姿位移作为运动目标，但仍要求有效、新鲜的 XR 输入。

摇杆回中会请求停止。精调中保持 Grip 重新接合，需要停止确认及新鲜的真实回中样本；由 Grip 松开触发的停止，则要求在停止后实际松开 Grip。切回粗定位之后，需要重新用 Trigger 对齐。

## 运动限制与停止

正式配置采用以下**指令上限**：

| 限制 | 粗定位跟随 | 摇杆模式 |
|---|---:|---:|
| 笛卡尔平移 | 60 mm/s | 80 mm/s |
| 笛卡尔姿态／J6请求 | 18 deg/s | 30 deg/s |
| 每个关节 | 24 deg/s | 32 deg/s |
| 50 Hz下关节单步 | 0.48 deg | 0.64 deg |

平移倍率0.7，摇杆死区0.15，采用线性响应。每只摇杆选一个分量，两只摇杆可组合。粗定位限制在 `safety`，摇杆限制在 `control.fine`；IK、反馈和关节约束可能降低实际速度。

每次启用运动时，先将跟随限制为20mm/s、6°/s，目标范围10mm／1°。右Trigger完成对齐，按右Grip小幅运动后松开。本轮匹配请求的停稳确认需在1秒内完成，且最大关节反馈漂移不超过1°；随后检测到真实的新鲜松Grip，才解锁配置的高档和摇杆模式。启动试停失败会结束本轮，不会放宽原有2秒停稳期限。这些是软件诊断准入条件，不是经过认证的实体停止上限。

摇杆指令领先反馈的硬界保留为5mm／3°，规划提前在80%处（4mm／2.4°）限速。接近规划界限时，`wait_for_feedback` 重复最后已校验的关节目标而不继续推进；保持输入，反馈跟上后可继续移动。连续等待1秒、真正超过硬界、松Grip、摇杆回中、输入失效，以及跟踪／空间／关节故障，仍进入相应的停止或保持流程。前导界限约束的是目标与实测反馈的差值，不是世界Z总行程。

输入超时仍为200ms，关节限位余量10°，跟踪误差界限5°，正常停稳确认期限2秒。停止期间禁止新的机械臂目标，不追加CANFD位置保持目标；重新接合仍须通过独立新鲜反馈的稳定性检查。

无限时入口使用 `unlimited_motion_budget: true` 和 `motion_budget_s: null`，只取消总运动时长预算。60秒入口采用相同速度、方向和保护，在运动、暂停、切模式之间共用一份预算。到期后停止新目标，但诊断记录继续到操作者退出。两个入口均应先松Grip、等待停稳，再按Ctrl+C结束。

## 相机与机器人状态记录

程序启动后录制处于待机。启动程序、短按左 Grip，或长按后没有完成最终松开，都不会开始正式分段。断线、无效／过期输入或冲突的左手按键会取消待确认手势。左 Trigger 立即结束当前分段。运行诊断日志与手动触发的图像分段分别保存。

单台 D435/D435i 可以记录 `rgb`、`depth` 或 `rgbd`。每次能够检测到的新 VR 输入连接都默认恢复 RGB；正常结束分段后保留所选模式。空闲时，每次新鲜的 X 按下事件切换一次模式。启动、记录或保存期间会锁定模式选择。输入不连续可能使分段以不完整状态结束。对于时间戳连续、持续时间极短的重连，SDK 缓存流可能无法将其区分出来。

```bash
# Camera recording and robot feedback only; no arm or gripper actuation.
./record_d435.sh --config "$PWD/toolkit/config.recording-d435.local.yaml"
```

RGB 保存为 JPEG；原始 Z16 深度保存为无损16位 PNG，元数据中包含 `depth_scale`。默认请求为640x480、30 FPS，实际协商的流配置会被记录。RGB 和深度不会自动对齐或滤波。

每个分段包含 `episode.json`、`events.jsonl`、`states.jsonl`、`frames.jsonl`，以及所选图像流的目录。机器人记录包含六个关节的实测角度、相邻实测增量、相对首个有效状态的增量，以及可用的指令增量。无效间隔会重置相邻增量的基准，并显式保留这一情况，不会虚构连续性。

机械臂读取时间区间与相机设备／接收时间戳，通过计算机单调时钟和有界状态配对建立关联。这是估计关系，不是硬件同步，也不是已知的曝光时间标定。相机内参和出厂深度到RGB外参，不能替代相机到机械臂的手眼标定。当前实现是本地单相机记录；多相机采集、ZED 支持和实时网络视频分发不在本次发布范围内。

## 面向训练数据的时间戳对齐

以计算机单调时钟作为统一的软件时间基准。记录保留相机设备时间戳及其映射值、机械臂查询起止时间和中点估计、VR 源时间戳、SDK 指令调用区间，以及日志可用／写入时间，以区分传感器／控制事件的估计发生时间与数据写入时间。机械臂状态包含可用的实测 TCP 位姿；不会自动将角速度或手柄位姿导出为训练动作标签。

```bash
# Offline alignment of an existing episode; no device IO.
./teleop.sh align-episode /path/to/episode --fps 30
```

离线处理保留原始文件，在新输出目录生成 `alignment.jsonl`、`training_index.jsonl`、`time_quality.json` 和 `calibration_template.json`。30 Hz 训练索引采用因果上已可用的图像、有界的实测关节状态插值，以及此前的指令信息。关节插值要求前后有效样本间隔不超过 50 ms；时钟重置、无效记录和长间断会被拒绝，不会跨越补齐。

这是软件对齐，不能证明曝光时刻已经硬件同步。没有通过 `--calibration` 提供实测时间标定时，质量报告不会把分段认定为可用于训练。ACT／pi0 数据集转换、任务／成功标签和手眼标定仍需另行完成。

## 仓库结构与私有数据

| 路径 | 内容 |
|---|---|
| `toolkit/teleop_toolkit/` | 控制、SDK 适配、停止、记录和规划 |
| `toolkit/tests/` | 离线回归与合成设备测试 |
| `toolkit/config*.yaml` | 通用配置模板 |
| `docs/` | 环境与验证说明 |
| `toolkit/runs/`、`toolkit/reports/`、`logs/`、`datasets/` | 本地生成输出，已被 Git 排除 |

不要提交本地配置、设备地址／串号、凭据、环境目录、数据集、日志或消费标记。生成的记录可能包含图像、手柄运动、机械臂位姿和现场配置；分享之前需要审查。仓库不包含明文账号存储或默认登录凭据。

发布变更之前，检查确切的暂存文件列表与差异，在待发布源码上运行离线测试，并核查凭据和机器专属配置。不要上传整个现场部署目录。第三方来源与许可证说明见 [THIRD_PARTY_NOTICES-ZH.md](THIRD_PARTY_NOTICES-ZH.md)。

运行 `./run_in_env.sh python scripts/check_release.py`，检查发布白名单、常见凭据模式和模板未确认状态。这项预检用于补充人工审查，不能检测出所有可能的信息泄露。
