# PICO4U / RealMan 遥操作与 D435 分段录制

面向 **PICO4U、RealMan RML63III-6FB 与单台 RealSense D435** 的增量遥操作工具包。右手控制末端与夹爪，左手控制数据录制；RGB、深度或双流均同时保存六关节实测角度与增量。

## 安装部署：先准备依赖

当前复现目标为 **Ubuntu 22.04 / Linux x86_64 / CPython 3.10**。源码没有打包现有电脑的环境、SDK二进制、PC Service、PICO安装包或现场配置，换电脑需要逐层安装。完整背景见[环境安装与复现](docs/ENVIRONMENT.md)。

### 1. 依赖分层与版本

| 层级 | 依赖 | 版本与安装方式 |
|---|---|---|
| 系统与构建 | Python、venv、Python头文件、G++、CMake、Git | Ubuntu 22.04、Python 3.10；系统包安装 |
| USB运行库 | libusb、libudev | 系统包`libusb-1.0-0`、`libudev1` |
| 核心Python包 | NumPy、PyYAML、Pillow、robotic-arm | `2.2.6 / 6.0.3 / 12.3.0 / 1.1.6`；顶层requirements安装 |
| 图像编码 | opencv-python-headless | `4.12.0.88`；顶层requirements安装，不依赖桌面显示 |
| Python构建工具 | pip、setuptools、wheel、pybind11、packaging | [requirements-build.txt](toolkit/requirements-build.txt)单独固定 |
| XR输入原生客户端 | `libPXREARobotSDK.so` | 固定官方源码提交，在目标电脑编译 |
| XR Python绑定 | `xrobotoolkit_sdk` | 现场源码版`1.0.2`；依赖上一行的原生库，单独构建 |
| RealSense Python接口 | pyrealsense2 | `2.59.1.11053`；单独校验官方wheel的SHA256安装 |
| VR通信程序 | XRoboToolkit PC Service、PICO端应用 | 单独安装和配对；现场使用过PC Service `1.0.0` |
| 设备与权限 | 机械臂控制器、D435 USB3、USB访问权限 | 按现场地址、固件与实际枚举结果核对 |

`robotic-arm`同时提供设备接口和厂家算法库；当前控制路径不依赖旧项目的Placo、URDF或模型网格。XR Python绑定、原生客户端库、PC Service是三个不同组件，不能只装一个Python包便认为VR链路已部署。

### 2. 获取源码并安装基础Python依赖

以下命令在目标Ubuntu电脑的新终端执行，先退出Conda环境且不加载ROS环境。私有仓库需要先用自己的GitHub帐号取得Git访问权限。

```bash
sudo apt update
sudo apt install -y git build-essential cmake python3.10 python3.10-venv python3.10-dev libusb-1.0-0 libudev1

git clone https://github.com/Lancerman2001/teleoper_cabinet.git
cd teleoper_cabinet
/usr/bin/python3.10 -m venv .venv
source .venv/bin/activate
python -m pip install -r toolkit/requirements-build.txt
python -m pip install -r requirements.txt
```

顶层[requirements.txt](requirements.txt)包含[核心依赖](toolkit/requirements-core.txt)和[图像编码依赖](toolkit/requirements-camera.txt)。OpenCV该版本在Python 3.10上要求NumPy `>=2,<2.3`，已固定的NumPy 2.2.6满足范围。

### 3. 编译XR原生客户端与Python绑定

**现场的`xrobotoolkit_sdk==1.0.2`来自源码，不能用同版本的PyPI安装命令复现。** 固定两个官方提交：

- [Python绑定：c64ccf6](https://github.com/XR-Robotics/XRoboToolkit-PC-Service-Pybind/tree/c64ccf6acd577a333e03b66fafe8efeeceb511b1)
- [原生客户端：85bac4d](https://github.com/XR-Robotics/XRoboToolkit-PC-Service/tree/85bac4dbc1fd5cef42c74a160d9c30aa3491f122)

上一步已安装固定构建工具。保持`.venv`已激活，从本仓库根目录执行：

```bash
teleop_repo_root="$PWD"
mkdir -p third_party_src
git clone https://github.com/XR-Robotics/XRoboToolkit-PC-Service-Pybind.git third_party_src/XRoboToolkit-PC-Service-Pybind
git -C third_party_src/XRoboToolkit-PC-Service-Pybind checkout c64ccf6acd577a333e03b66fafe8efeeceb511b1
mkdir -p third_party_src/XRoboToolkit-PC-Service-Pybind/tmp
git clone https://github.com/XR-Robotics/XRoboToolkit-PC-Service.git third_party_src/XRoboToolkit-PC-Service-Pybind/tmp/XRoboToolkit-PC-Service
git -C third_party_src/XRoboToolkit-PC-Service-Pybind/tmp/XRoboToolkit-PC-Service checkout 85bac4dbc1fd5cef42c74a160d9c30aa3491f122

cd third_party_src/XRoboToolkit-PC-Service-Pybind
teleop_xr_native="$PWD/tmp/XRoboToolkit-PC-Service/RoboticsService/PXREARobotSDK"
cmake -S "$teleop_xr_native" -B "$teleop_xr_native/build" -DCMAKE_BUILD_TYPE=Release
cmake --build "$teleop_xr_native/build" --parallel 2
test -f "$teleop_xr_native/build/libPXREARobotSDK.so"
mkdir -p lib include
cp "$teleop_xr_native/build/libPXREARobotSDK.so" lib/
cp "$teleop_xr_native/PXREARobotSDK.h" include/
cp -r "$teleop_xr_native/nlohmann" include/
export CMAKE_PREFIX_PATH="$(python -m pybind11 --cmakedir)${CMAKE_PREFIX_PATH:+:$CMAKE_PREFIX_PATH}"
python -m pip install . --no-build-isolation
cd "$teleop_repo_root"
```

逐步确认成功，原生库构建失败时先处理错误，再继续安装绑定。这里仅构建客户端库，不构建Qt PC Service，也不调用上游会创建／删除环境的一键安装脚本。

保留`third_party_src/XRoboToolkit-PC-Service-Pybind/lib/`。启动器会把它加入动态库搜索路径。旧环境扩展带有机器相关的RUNPATH，迁移时应在新电脑重建；仅复制一个`.so`或Python wheel不足以保证加载成功。Python构建工具按本机独立环境中实测版本固定；系统工具与库没有完整锁定，仍不保证跨平台二进制兼容。

### 4. 安装RealSense接口与USB权限

在同一虚拟环境、仓库根目录单独执行：

```bash
python -m pip install --require-hashes --no-deps -r toolkit/requirements-realsense.txt
```

[RealSense依赖文件](toolkit/requirements-realsense.txt)只匹配官方`pyrealsense2-2.59.1.11053-cp310-cp310-manylinux1_x86_64.whl`，SHA256为`0e65f451c67a76c47bb340dd8536067cec7f454d7170f1b9bf97105795291f38`。不要把这个带哈希的文件直接并入普通requirements安装；其他Python版本、CPU或系统需要对应wheel及其自己的官方哈希。

该wheel包含原生RealSense代码，不链接系统`librealsense2.so`；仍依赖系统libusb／libudev。此wheel没有额外`Requires-Dist`，因此单独使用`--no-deps`。设备访问需要合适的USB连接和udev权限，按[官方Linux安装说明](https://github.com/realsenseai/librealsense/blob/master/doc/distribution_linux.md)配置。Python接口、系统SDK、USB权限是不同层，`import`成功不能证明相机可采集。现有电脑安装Python绑定时没有重装系统SDK、ROS、驱动或固件。

### 5. 安装PC Service与PICO端应用

按照[PC Service发布页](https://github.com/XR-Robotics/XRoboToolkit-PC-Service/releases)和[Unity Client说明](https://github.com/XR-Robotics/XRoboToolkit-Unity-Client)安装匹配程序。当前输入设备是**PICO4U**；参考过的Quest项目不能代替PICO端适配和逐键检查。

运行时先启动PC Service，再从PICO应用连接电脑并开启数据发送（Send）。头显与工控机需要互通，工控机与机械臂控制器也需要正确路由。SDK日志中的`127.0.0.1:60061`是工控机上的本机服务地址，不是机械臂IP。本仓库没有自动安装或启用开机运动服务。

### 6. 离线验收与启动环境

```bash
python -m pip check
./teleop.sh --help
./teleop.sh verify --report /tmp/teleop-verification.json
./teleop.sh demo --dry-run --output /tmp/teleop-demo
./run_in_env.sh python -c 'import pyrealsense2; import importlib.metadata; print(importlib.metadata.version("pyrealsense2"))'
```

上述命令不连接实际设备。`verify`导入核心依赖和XR绑定，执行假设备／算法回归；RealSense另做纯导入检查。发布版本已有**416项离线检查通过**，结果见[验证快照](docs/validation_snapshot.json)。软件回归不能替代真机通信、方向、停止和录制验收。

为核对迁移步骤，另在本机以系统Python **3.10.12**新建独立环境，安装全部固定依赖、从干净固定提交重新编译XR原生库与绑定，7包导入、`pip check`及**416项回归再次通过**，不继承原Conda／ROS环境。[安装验证快照](docs/installation_snapshot.json)保存版本、源码哈希和检查范围。

本机缺少`python3.10-venv`，本次为避免修改系统，使用`--without-pip`和官方哈希核验的pip wheel引导该独立环境；未原样验证前面的apt安装及普通venv创建。新机器仍应先装清单中的`python3.10-venv`。这次检查复用了主机已有系统库／udev，未启动PC Service、相机或机械臂，不等于全新系统的设备部署验收。

`verify`不强制核对所有发行版本，`pip check`也不检查原生库加载路径。可额外核对安装版本：

```bash
./run_in_env.sh python - <<'PY'
from importlib.metadata import version
for name in ("numpy", "PyYAML", "Pillow", "opencv-python-headless",
             "robotic-arm", "xrobotoolkit_sdk", "pyrealsense2"):
    print(name, version(name))
PY
```

默认解释器为本仓库`.venv/bin/python`。复用已有隔离环境时可设置：

```bash
export TELEOP_ENV_PREFIX=/absolute/path/to/python310/environment
export TELEOP_XR_LIB=/absolute/path/to/XRoboToolkit-PC-Service-Pybind/lib
```

启动器隔离继承的ROS／Conda Python搜索路径；若额外包原来仅通过某个目录注入，需要显式配置`TELEOP_EXTRA_PYTHONPATH`，或优先安装到所选环境。解释器覆盖、路径规则及安装限制见[环境说明](docs/ENVIRONMENT.md#启动器的环境约定)。

### 7. 迁移时单独核对的现场信息

依赖装好之后，还需从原部署记录中整理这些信息；它们没有写入通用模板：

- 控制器IP／端口、机械臂型号与固件、当前工作坐标和工具坐标设置。
- 已验证的轴约定、平移倍率、速度、工作框和停止模式；保留原配置副本，再在新现场重新核对。
- PC Service与PICO应用的实际版本、连接地址及Send设置。当前没有把整套服务／头显安装包锁定进仓库。
- 相机型号、串号、USB连接、保存盘与容量；已有相机到机械臂的标定文件应另外迁移，模板不提供该标定。

先依次检查离线环境、只读反馈、单独输入、干运行和相机录制，再按已完成的现场确认启用动作。新环境通过回归，只证明对应的软件检查通过。

## 首次配置与运行入口

### 本地配置

三个模板各有用途，均使用文档占位IP `192.0.2.1`。复制后编辑自己的地址、数据目录和现场参数，`*.local.yaml`已被Git忽略：

```bash
cp toolkit/config.yaml toolkit/config.local.yaml
cp toolkit/config.recording-d435.yaml toolkit/config.recording-d435.local.yaml
cp toolkit/config.gripper-startup-ab.yaml toolkit/config.gripper-startup-ab.local.yaml
```

| 模板 | 用途 | 执行器权限 |
|---|---|---|
| [config.yaml](toolkit/config.yaml) | 常规右手遥操作 | 真实动作还需显式启用和现场检查 |
| [config.recording-d435.yaml](toolkit/config.recording-d435.yaml) | 单D435与机械臂反馈录制 | 臂、夹爪只读 |
| [config.gripper-startup-ab.yaml](toolkit/config.gripper-startup-ab.yaml) | 夹爪断电后的A/B专项 | 只允许夹爪，禁用全部臂控制路径 |

真实臂运动的`axes_confirmed`、`emergency_stop_confirmed`默认均为`false`，工作空间上下限为`null`，启动会拒绝未确认配置。这些字段需要依据现场检查填写。工作空间是TCP位置框，不是完整的机械臂、夹爪和环境碰撞模型。

### 分层检查

```bash
# 只读取控制器与夹爪反馈，不读取VR
./teleop.sh status --config "$PWD/toolkit/config.local.yaml"

# 只查看左手输入与连接代次，不连接机械臂或相机
./teleop.sh left-inputs --seconds 60

# 读取VR与机械臂、计算目标，但不发执行器指令
./teleop.sh dry-run --config "$PWD/toolkit/config.local.yaml"

# 单D435分段录制，臂与夹爪只读；等待左Grip开始
./record_d435.sh --config "$PWD/toolkit/config.recording-d435.local.yaml"
```

同一时刻只运行一个XR反馈客户端，避免占用已有反馈流。需要生成当前TCP附近的配置草案时，可用`prepare`；它只读取反馈，并保留未确认状态，不证明该范围无碰撞：

```bash
./teleop.sh prepare --config "$PWD/toolkit/config.local.yaml" --output "$PWD/toolkit/config.prepared.local.yaml"
```

### 常规遥操作与同步录制

完成现场核对后，显式启用真实动作；终端还会要求输入`ENABLE`：

```bash
./teleop.sh run --config "$PWD/toolkit/config.local.yaml" --enable-motion

# 在同一遥操作进程中加入左手分段录制
./teleop.sh run --config "$PWD/toolkit/config.local.yaml" --enable-motion --record-episodes
```

不传`--enable-motion`时，`run`仍为干运行。`record_d435.sh`专用入口始终只读，右手按键不会通过它驱动机械臂或夹爪。普通遥操作需另行完成夹爪就绪检查；断电后的供电／初始化使用后文独立专项。

## 右手柄：末端跟随与夹爪

以下映射用于常规遥操作，输入字段由XRoboToolkit提供。

| 右手输入 | 功能 | 触发条件与细节 |
|---|---|---|
| Trigger按一下 | 对齐并固定本轮手柄→机械臂轴映射 | Grip松开时的新上升沿；记录当前手柄与末端姿态，不回零、不主动移动机械臂 |
| Grip按住＋移动手柄 | 相对末端位置跟随 | 已完成Trigger对齐；首次接合捕获当前手柄／末端参考，不下发该首帧目标 |
| Grip按住＋转动手腕 | 相对末端姿态跟随 | 使用同一段参考；旋转死区与SLERP滤波后，再受姿态、关节速度约束 |
| Grip松开 | 请求停止，结束本段跟随 | 清除离合参考，保留Trigger轴映射；停止确认后可重新接合 |
| A按一下 | 夹爪打开 | 请求开口位置`1000`；独立于Grip与Trigger对齐 |
| B按一下 | 夹爪闭合 | 请求开口位置`1`；独立于Grip与Trigger对齐 |
| 摇杆、摇杆点击、菜单键 | 未分配 | 当前臂控制路径没有使用这些输入 |

建议顺序：**松开按键 → Trigger对齐并松开 → 按住Grip跟随 → 松Grip停止 → 停稳后重新握Grip继续**。重新握Grip会以当时的反馈建立新参考，松开期间挪动手柄不会累计成下一段的补追目标。Grip按住时Trigger对齐会被忽略。

默认Grip阈值为`0.9`，Trigger按下／释放阈值为`0.8 / 0.2`。A/B只认新按下沿，双键同按忽略，常规请求限频10Hz；夹爪需已启用、在线且无错误，HOLD期间抑制请求。普通夹爪worker使用有界队列；冷启动专项另有“忙时不排队”规则。开口数值是厂家控制量，不是毫米。

左手录制与右手离合相互独立：松右Grip不等于保存视频，左Trigger保存也不代替右Grip释放。右Trigger不刷新视频模式。

## 左手柄：选择模式与分段录制

| 左手输入 | 功能 | 适用状态 |
|---|---|---|
| Grip按一下 | 开始新段 | 待机时；相机预热完成后进入正式录制 |
| Trigger按一下 | 结束并保存当前段 | 初始化／录制期间接受有效停止输入 |
| X每按一下 | RGB → 深度 → RGB＋深度 → RGB | 仅待机；新按下沿立即计一步，释放后可再按，不要求快速双击／三击 |
| Y、摇杆、摇杆点击、左手位姿 | 预留 | 不控制机械臂 |

每个可观察的新VR输入连接默认**RGB**：X按一次为深度、两次为双流、三次回RGB。在同一连接内正常保存后保留当前模式；初始化、录制和保存时锁定模式，冲突输入不排队。

录制状态为`IDLE → STARTING → RECORDING → SAVING → IDLE`。STARTING会等待每路所选流至少3个连续、新鲜帧并检查计数／时序，预热数据不混入正式片段。按下开始到实际READY存在启动延迟，两者时间均记录。

### VR连接刷新边界

当前SDK没有真实VR连接ID。本程序依据输入时间戳推进、默认1000ms停更和确认的时序重启推断输入代次；首次缓存值需要后续推进才建立连接。单个乱序、重复缓存或按钮坏值不会直接刷新模式。

新代次恢复RGB后，必须再读到新鲜的左键全释放才能接受START／X，握着按键重连不会自动录制。STARTING／RECORDING期间断流会把旧段收尾为`incomplete`；SAVING期间重连则保留旧段，保存结束再应用RGB重置。

**极短且时间戳连续的实际重连，或VR退出界面后仍持续发送Tracking，可能无法被现有字段识别。** PICO4U左键物理逐键及真实退出／重连流程仍待验收，不能把逻辑回归视为已完成该真机验证。

## 技术实现

### 控制与采集架构

```mermaid
flowchart LR
    PICO[PICO4U] --> PC[XRoboToolkit PC Service]
    PC --> XR[原生客户端与Python绑定]
    XR --> RIGHT[右手输入与控制状态机]
    RIGHT --> MAP[坐标映射与Grip相对目标]
    MAP --> PLAN[限速 / IK / 关节与工作空间约束]
    PLAN --> SDK[RealMan SDK]
    SDK --> ARM[机械臂与夹爪]
    ARM --> STATE[实测反馈与时间区间]
    STATE --> PLAN
    XR --> LEFT[左手按键与连接代次]
    LEFT --> EP[分段录制状态机]
    STATE --> EP
    EP --> WORKER[独立采集与写盘进程]
    CAM[D435] --> WORKER
    WORKER --> DATA[图像 / 状态 / 帧索引 / 元数据]
```

相机采集、编码与episode文件写盘在独立`spawn`进程。父流程通过有界队列非阻塞提交机器人状态，STOP有独立共享令牌，不被满状态队列吞掉。原有会话级审计仍由父流程的`SessionRecorder`维护；不能据此认为控制循环完全没有磁盘IO。

### 坐标映射与相对运动

SDK输入为位置（米）和`xyzw`四元数，内部姿态使用`wxyz`四元数。右Trigger根据当前手柄与机器人反馈姿态求出轴映射`M`并冻结；每次Grip接合记录手柄参考`h0`与末端参考`p0, R0`。

```text
位置目标：p* = p0 + scale × M × (h - h0)
相对转动：D  = M × Rh × Rh0ᵀ × Mᵀ
旋转滤波：F0 = I；Ft = SLERP(Ft-1, D, alpha)
姿态目标：R* = Ft × R0
```

小于旋转死区的`D`先置为单位旋转。`scale_factor`只缩放平移位移，不是关节或姿态的速度倍率；姿态采用相对旋转与四元数滤波，避免直接累加欧拉角。

常规模板的`xr_axis_convention=I`，`tool_axes_in_controller=diag(1,-1,-1)`，表示工具X沿手柄X、工具Y/Z反向。它是约定值，需现场核对；D435只读模板含有不同轴约定且不驱动机械臂，不能混用为现场已验证标定。此处的Trigger轴对齐也不等于相机—机械臂手眼标定。

### 规划、逆解与发送

默认`backend: joint`：先对末端目标限速，使用厂家算法求逆解；接合时用实测关节角初始化，随后以上一已接受的关节目标作为seed。规划检查关节限位、关节速度／步长、反馈跟踪误差与TCP工作框。逆解失败时最多进行5次折半回退；无法得到有效目标时进入HOLD。卡顿后的规划`dt`最多按一个名义周期计算，不以长间隔放大下一步。

通过约束后，关节目标由`rm_movej_canfd`透传，当前参数为`follow=False, expand=0, trajectory_mode=0, radio=0`。可选`pose`后端同样先经过规划／逆解约束，再调用`rm_movep_canfd`，并非绕过约束直接发送手柄位姿。

目标领先默认受50mm位置和20°姿态约束。`intent_policy`默认`hold`，超出允许目标范围时进入HOLD；可选`bounded`先投影到允许范围。位置／姿态推进默认`coupled`，源码中的`independent`策略与提速候选不能直接当作当前已启用、已通过真机验收的行为。

### 软件速度与保护参数

下表是**仓库常规模板`toolkit/config.yaml`**的值，不是机械臂厂家设计上限，也不代表现场当前活动配置：

| 参数 | 默认值 | 含义 |
|---|---:|---|
| `control.rate_hz` | 50Hz | 20ms名义控制周期 |
| `control.scale_factor` | 0.5 | 手柄平移100mm，对应50mm位置意图；仍需限速 |
| `max_linear_speed_m_s` | 0.03m/s = 30mm/s | 末端命令轨迹平移速度上限 |
| `max_angular_speed_deg_s` | 12°/s | 末端命令轨迹姿态角速度上限 |
| `max_joint_velocity_deg_s` | 20°/s | 各关节命令速度上限 |
| `max_joint_step_deg` | 0.4° | 单步关节角上限，并与速度×dt取更小值 |
| `rotation_deadband_deg` / `rotation_alpha` | 1° / 0.25 | 相对姿态死区与逐帧SLERP滤波系数 |
| `max_joint_tracking_error_deg` | 5° | 命令与反馈允许的关节跟踪差 |
| `max_position_lead_m` / `max_orientation_lead_deg` | 50mm / 20° | 目标相对实测末端的领先限制 |
| `xr_timeout_ms` | 200ms | 右手运动输入停更门限 |
| `xr_jump_position_m` / `xr_jump_angle_deg` | 150mm / 60° | 单帧异常跳变门限 |
| `control.motion_budget_s` | 10s | 首次Grip接合起的连续墙钟运动预算，松开不重置 |

此前现场常规测试使用过**20mm/s、6°/s、各关节8°/s**，50Hz下对应名义上限0.4mm、0.12°、0.16°／步；这与上表模板不同。`config.recording-d435.yaml`也保留20／6／8，但其执行器禁用，这些值不会通过只读入口驱动机械臂。实际速度还受姿态滤波、逆解、各关节约束、控制器响应与跟踪误差影响，不能把命令上限当成实测速度。

### 释放停止与恢复

松Grip或输入异常触发停止时，先锁住后续臂目标，再请求配置的SDK停止接口；**停止与清理期间不追加CANFD“当前位置保持”目标**。`robot.stop_mode`可选`slow`／`quick`，常规模板未填写时默认`slow`。

SDK返回成功只表示接口调用成功。软件继续检查ACK之后的反馈：原始1秒期限内至少3次独立读取、观察窗口至少120ms、各关节窗口极差不超过0.02°，并要求反馈年龄／间隔不超过80ms。确认后，还需停止确认之后新到达的真实、新鲜Grip释放样本，再允许接合；重新接合捕获新参考。输入失效或跳变撤销对齐时，还需要重新Trigger对齐。

**0.02°是稳定窗口内的极差，不是从松Grip到停稳的总漂移上限。** 当前停止链已有软件回归，物理停止超调仍待复测，尚不能宣称零超调。运动预算耗尽则本轮锁定HOLD，不会因松握Grip自动续时。

## 相机模式、六关节增量与时间对应

### 三种采集模式

| 模式 | 实际启用的数据流 | 保存方式 |
|---|---|---|
| `rgb` | 彩色BGR8 | JPEG，默认质量95 |
| `depth` | 原始深度Z16 | 无损16位PNG，保留深度尺度 |
| `rgbd` | 彩色＋深度 | 分别保存并记录各自帧时间与计数 |

默认请求640×480、30FPS，实际协商到的配置写入元数据。三种模式都记录机械臂状态。当前不做RGB／深度像素对齐、深度滤波或点云计算；双流不表示两张图具有完全相同的曝光时刻。默认串号为空时只允许唯一D435／D435i，多台设备必须显式指定串号。

深度PNG保存传感器原值，换算关系为`深度米数 = uint16像素值 × depth_scale`；它不是伪彩色视频，也不能脱离该段元数据直接当毫米读取。

### 文件结构

```text
datasets/session-*/
  ...                         # 会话配置、控制与停止审计
  episodes/episode-*/
    rgb/*.jpg                 # rgb / rgbd模式
    depth/*.png               # depth / rgbd模式
    states.jsonl              # 机器人与可用手柄状态
    frames.jsonl              # 每帧时间、文件与状态配对
    events.jsonl              # 按键、阶段与异常
    episode.json              # schema v2、配置、连接代次、标定参数和质量结果
```

| `states.jsonl`主要字段 | 含义 |
|---|---|
| `joint_deg` | 六轴实测绝对角度，单位度，保留原始多圈值 |
| `measured_dq_deg` | `q_i − q_(i−1)`，连续有效反馈间的实测增量 |
| `measured_dq_from_first_deg` | `q_i − q_0`，相对本段首个有效样本的增量 |
| `command_joint_deg` / `command_dq_deg` | 可用时记录的目标／目标增量；不表示已执行或实测运动 |
| `dt_s` / `observed_dt_s` | 正时间差（首样本／非增为null）／原始观测间隔，单位秒；有效性结合`delta_valid`判断 |
| `delta_valid` / `delta_baseline_reason` | 相邻增量有效性与重新建立基线的原因 |
| `actual_pose` / `gripper` | TCP与夹爪反馈 |
| `xr` / `left_controls` | 可用的手柄输入 |
| `state_timestamp_ns` / `xr_connection_generation` | PC估计状态时刻／本段输入代次 |

首个有效样本的相邻增量为`null`，相对首样本增量为六个零。默认间隔超过100ms、时间不递增、反馈无效或单关节突跳超过30°时，不伪造相邻增量，记录`null`与原因；正的`dt_s`仍可能跨越无效缺口，不能单独用它判断增量有效。恢复后重新建立相邻基线，**相对首样本的原点不变**。这里记录的是采样差分，不是关节速度指令，也不会盲目按±180°取模。

### 时间戳与状态配对

所有主机侧对应关系使用PC单调时钟。机器人状态保存实际关节／TCP查询的时间区间，中点作为`state_timestamp_ns`估计；控制器没有提供真实采样时刻，查询中点不等于硬件采样时间。

每个相机帧保存原始`device_timestamp_ms`、`timestamp_domain`、各流`frame_number`与`pc_received_ns`。SDK global／system时间可用时，通过主机wall／monotonic锚点映射；不适合映射或异常时回退到主机接收时间，保留`timestamp_source`、时序分段和不确定原因，不宣称已知曝光时间精度。

配对在已接收的有限机器人状态缓存内进行：默认最多等待约100ms，优先做关节线性插值估计，再采用有界的`nearest_estimated`，无法满足条件则明确`unpaired`。索引保留所用状态行与估计方法；`frames.jsonl`按`frame_index`提交有序，不等于设备曝光严格同步。

`episode.json`保存实际流配置、相机内参、深度尺度、双流时的厂家depth→RGB外参、预热证据和计数；连接代次、中断原因也保存在其中及帧／状态字段，`events.jsonl`不保证覆盖完整连接生命周期。**这些不包含相机→机械臂空间标定，也不能替代有效时间偏差、抖动、漂移的物理测量。当前不是硬件同步系统。**

### 完整性与故障收尾

片段先标记未完成，保存结束才更新结果。相机／编码／写盘异常、状态队列饱和、缺失状态配对或输入中断会留下失败／不完整原因，已有部分数据保留；关闭等待有上限。`data_complete`表示程序检查到的文件／状态与配对完整性，不保证传感器零丢帧、示教质量或物理同步。帧号跳跃另作诊断，不能仅凭它归因到USB、相机或写盘某一层。

## 夹爪冷启动：仅A/B专项

机械臂重新上电后，末端12V与夹爪初始化状态可能尚未恢复。`gripper_ab.sh`提供独立流程，**不执行臂运动、对齐、回零或臂停止指令**。它没有被做成自动开机动作，也不能把本专项的冷启动支持当作普通遥操作已自动完成供电初始化。

填写本地专项配置、确认夹爪开合区域后运行；`--enable-motion`在这里仅允许夹爪动作，仍需输入`ENABLE`：

```bash
./gripper_ab.sh --config "$PWD/toolkit/config.gripper-startup-ab.local.yaml" --enable-motion
```

- 先松开A/B，等待新鲜输入。
- 检测为0V时，首次A只恢复12V；下一次A才初始化并可能实际打开夹爪。
- 已有12V但尚未初始化时，A可直接初始化／打开。只有在线、无错误等反馈确认后才进入READY。
- READY前B不执行；READY后A打开、B闭合。忙时新的A/B不排队。

该专项要求厂家RS485默认协议配置、115200波特率、RM_ARM+关闭，只接受0V／12V状态；协议或反馈不符合预期时报告问题，不盲目反复初始化。已有操作者重启后观察到夹爪正常开合的记录，详见[验证状态](docs/VALIDATION.md)。

## 验证状态与后续范围

| 项目 | 当前证据与边界 |
|---|---|
| 软件回归 | 既有隔离环境与新建系统Python环境均通过416项；设备通信使用假设备 |
| A/B夹爪冷启动 | 操作者观察到真实夹爪开合；专项没有发送臂目标或臂停止 |
| 单D435三模式 | 均有真实短采集，深度PNG回读一致 |
| 真相机＋真机械臂反馈 | 有3秒只读联测，146组六轴反馈、89张RGB、90张深度；未进行受控运动验收 |
| 双流连续采集 | 30秒真实D435＋模拟关节：899张RGB、897张深度、1479组状态；不代表真机运动或长期性能验收 |
| PICO左键／真实重连 | 软件逻辑与回归已完成，物理流程待验收 |
| 停止超调与提速 | 停止链已做软件修改，物理复测未完成；提速候选未启用 |
| 时空标定 | 已记录所需时间与厂家相机参数，物理时间／相机到机械臂空间标定待完成 |

详细证据见[验证记录](docs/VALIDATION.md)。目前实现的是**单D435本地分段数据集**；MP4导出、多相机四路采集、实时网络视频推送和ZED深度尚未实现，新机器完整安装和新版本设备组合也需单独核验。

## 源码导航与常见部署问题

| 模块 | 主要职责 |
|---|---|
| [mapping.py](toolkit/teleop_toolkit/mapping.py) / [control.py](toolkit/teleop_toolkit/control.py) | Trigger坐标映射、Grip离合、右键状态机 |
| [planner.py](toolkit/teleop_toolkit/planner.py) / [hardware.py](toolkit/teleop_toolkit/hardware.py) | 位姿／关节约束、厂家算法和SDK边界 |
| [runtime.py](toolkit/teleop_toolkit/runtime.py) / [stop_monitor.py](toolkit/teleop_toolkit/stop_monitor.py) / [stop_gate.py](toolkit/teleop_toolkit/stop_gate.py) | 调度、停止确认和重新接合门禁 |
| [gripper_startup.py](toolkit/teleop_toolkit/gripper_startup.py) | 独立A/B冷启动专项 |
| [episode_keys.py](toolkit/teleop_toolkit/episode_keys.py) / [xr_recording_stream.py](toolkit/teleop_toolkit/xr_recording_stream.py) | 左手录制按键、输入代次与RGB刷新 |
| [episode_recording.py](toolkit/teleop_toolkit/episode_recording.py) / [realsense_capture.py](toolkit/teleop_toolkit/realsense_capture.py) | 分段进程、六轴增量、图像与估计时间配对 |
| [tests/](toolkit/tests) | 离线模拟、SDK边界、停止与录制回归 |

| 现象 | 优先检查 |
|---|---|
| 找不到Python／模块 | `.venv`是否创建、依赖是否装入所选解释器、环境变量是否仍指向旧机器 |
| 找不到`libPXREARobotSDK.so` | 是否先编译原生客户端、保留`lib/`，`TELEOP_XR_LIB`是否指向正确目录 |
| 有SDK连接日志但输入为零／停更 | PC Service、PICO连接与Send、追踪状态；是否同时启动多个XR客户端 |
| Python可导入但相机无法采集 | USB3枚举、线缆／带宽、udev权限、设备是否被其他程序占用 |
| 真实运动被拒绝 | 本地IP、现场确认、工作框、显式启用与当前HOLD／停止门禁原因 |

现场配置、运行数据、日志、检查点、设备标识和第三方二进制不随源码上传。第三方来源与许可见[THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md)；本仓库未擅自为整个项目添加开源许可证。
