# 环境安装与复现

目标环境为 **Ubuntu 22.04、Linux x86_64、CPython 3.10**。以下命令用于新建独立环境，不会启动相机、XR 或机械臂。先在克隆后的仓库根目录执行安装，再完成离线检查；设备连接另按现场配置进行。

## 已记录的依赖版本

| 组件 | 现场版本 | 用途 |
| --- | --- | --- |
| Python | 3.10.22 | 解释器；XR 扩展为 CPython 3.10 / Linux x86_64 构建 |
| NumPy | 2.2.6 | 数值与图像数组 |
| PyYAML | 6.0.3 | 配置读取 |
| Pillow | 12.3.0 | 离线模拟图像 |
| opencv-python-headless | 4.12.0.88 | JPEG 彩色图、无损 uint16 深度 PNG 保存 |
| robotic-arm | 1.1.6 | RealMan SDK、厂家离线算法及设备接口 |
| xrobotoolkit_sdk | 源码版 1.0.2 | PICO / XRoboToolkit 输入适配 |
| pyrealsense2 | 2.59.1.11053 | D435 / D435i Python 采集接口 |
| pip / setuptools / wheel | 26.2.1 / 84.2.1 / 0.48.0 | 本机独立迁移环境实测的Python安装／构建工具 |
| pybind11 / packaging | 3.1.0 / 26.3 | XR绑定构建与wheel依赖 |

这些版本来自现场环境和已保存的依赖检查结果；本仓库没有包含完整系统镜像、所有构建工具及间接依赖的锁定文件。它也不依赖旧项目的 Placo、URDF 或模型网格。

## 本机独立环境安装验证（2026-10-31）

使用系统Python3.10.12新建独立venv，未继承现场Conda／ROS。固定Python依赖、RealSense官方哈希wheel、两份干净固定提交的XR客户端／绑定构建均成功；显式CMake构建、7包导入、`pip check`及416项完整离线回归通过。CMake为3.22.1，G++为11.4.0。安装版本、源码及requirements哈希见[installation_snapshot.json](installation_snapshot.json)。

本机未安装`python3.10-venv`，普通venv创建因缺少ensurepip失败。本次没有修改系统，改用`--without-pip`及官方SHA256核验的pip wheel引导新环境；下文apt前置清单包含此缺项，但未实际执行apt安装验证。XR源码从现有Git对象按固定提交干净导出，未重新验证网络clone下载。主机原有系统库和RealSense udev配置仍存在，因此本次不证明全新系统USB权限或相机可用，也未安装／启动PC Service、PICO应用、XR输入或机械臂。

## 创建虚拟环境

新电脑若缺少 Python 开发与 C++ 构建工具，可先安装：

```bash
sudo apt update
sudo apt install -y git build-essential cmake python3.10 python3.10-venv python3.10-dev libusb-1.0-0 libudev1
```

在未激活Conda、未加载ROS的新终端中，从本仓库根目录创建 `.venv`：

```bash
/usr/bin/python3.10 -m venv .venv
source .venv/bin/activate
python -m pip install -r toolkit/requirements-build.txt
python -m pip install -r requirements.txt
```

顶层 [requirements.txt](../requirements.txt) 安装 core 和 OpenCV 依赖。XR SDK 需要下一节的单独构建；RealSense 的特定 wheel 校验也单独执行，避免一个带哈希的条目让其他依赖进入不完整的 `--require-hashes` 安装。

已有可用环境可以通过后述环境变量指定，无需覆盖或删除已有环境。OpenCV 4.12.0.88 在 Python 3.10 上要求 NumPy `>=2,<2.3`，这里的 NumPy 2.2.6 满足该范围。

## 构建现场使用的 XR SDK 1.0.2

官方 [PyPI 项目](https://pypi.org/project/xrobotoolkit-sdk/) 没有发布 `1.0.2`，因此不能使用 `pip install xrobotoolkit-sdk==1.0.2` 复现现场环境。现场使用下列两个干净源码提交：

- Python 绑定：[`c64ccf6acd577a333e03b66fafe8efeeceb511b1`](https://github.com/XR-Robotics/XRoboToolkit-PC-Service-Pybind/tree/c64ccf6acd577a333e03b66fafe8efeeceb511b1)
- 原生客户端 SDK：[`85bac4dbc1fd5cef42c74a160d9c30aa3491f122`](https://github.com/XR-Robotics/XRoboToolkit-PC-Service/tree/85bac4dbc1fd5cef42c74a160d9c30aa3491f122)

上一步已安装固定构建工具。保持 `.venv` 已激活，并从本仓库根目录开始。下面只构建客户端原生库和 Python 绑定；不构建 Qt PC Service，也不调用上游自动创建、删除环境的安装脚本。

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

逐步检查命令是否成功。若原生库没有生成，先处理构建错误，不能跳过 `test -f` 和复制步骤。这里显式调用CMake，避免上游 `build.sh` 中未引用路径的问题；不运行PC Service的Qt构建。[requirements-build.txt](../toolkit/requirements-build.txt)固定本机独立迁移环境实测的Python构建工具；系统工具与库仍未完整锁定，固定源码提交不等于按字节相同的构建结果。

保留 `third_party_src/XRoboToolkit-PC-Service-Pybind/lib/`。旧版扩展依赖其中的 `libPXREARobotSDK.so`；现场扩展还带有旧电脑的绝对 RUNPATH，因此应在目标电脑重建，而不直接复制现场 `.so` 或 wheel。本仓库的启动器默认将上述本仓库目录加入动态库搜索路径。

官方 PyPI 另有 `xrobotoolkit-sdk==1.1.0`。该版本与现场 1.0.2 的 PC Service / 头显组合没有完成等价真机验证，不能在复现说明中直接替换后沿用原验收结论。[官方 Python 绑定安装说明](https://github.com/XR-Robotics/XRoboToolkit-PC-Service-Pybind#installation)

## 安装 RealSense Python 绑定

在上述目标平台、已激活的环境中单独安装：

```bash
python -m pip install --require-hashes --no-deps -r toolkit/requirements-realsense.txt
```

[requirements-realsense.txt](../toolkit/requirements-realsense.txt) 固定 `pyrealsense2==2.59.1.11053`，SHA256 为：

```text
0e65f451c67a76c47bb340dd8536067cec7f454d7170f1b9bf97105795291f38
```

该哈希只对应官方 `pyrealsense2-2.59.1.11053-cp310-cp310-manylinux1_x86_64.whl`。这版 wheel 的 METADATA 没有 `Requires-Dist`，所以此处对这个单独依赖使用 `--no-deps`。其他 Python、CPU 或操作系统应从[官方发布文件](https://pypi.org/project/pyrealsense2/2.59.1.11053/#files)选择对应 wheel，核对它自己的官方 SHA256，再调整安装文件；不能复用这里的哈希或改为安装未经核实的二进制。

wheel 包含自身的原生 RealSense 代码，不链接系统 `librealsense2.so`，但仍依赖系统 `libusb-1.0.so.0`、`libudev.so.1`；前面的apt清单包含其运行包。现场已有系统 librealsense2 2.59.1，安装 Python 绑定没有更改系统 SDK、ROS、驱动或固件。新电脑还需要可访问 USB 设备的权限；系统安装及 udev 设置按[官方 Linux 安装说明](https://github.com/realsenseai/librealsense/blob/master/doc/distribution_linux.md)处理。Python 导入成功不能代替 USB3 枚举、真实 RGB/深度流或时间标定验证。

## 启动器的环境约定

从本仓库调用 `./teleop.sh` 等入口时：

| 变量 | 默认值与作用 |
| --- | --- |
| `TELEOP_ENV_PREFIX` | 本仓库 `.venv`；用于解释器和环境库目录 |
| `TELEOP_PYTHON` | 未指定时使用 `$TELEOP_ENV_PREFIX/bin/python`；可显式指定解释器 |
| `TELEOP_XR_LIB` | 本仓库 `third_party_src/XRoboToolkit-PC-Service-Pybind/lib`；可指定已有原生客户端库目录 |
| `TELEOP_EXTRA_PYTHONPATH` | 默认空；仅在确有需要时显式添加额外包路径 |

若只指定 `TELEOP_PYTHON` 而未指定 `TELEOP_ENV_PREFIX`，启动器会由解释器的 `bin` 父目录推导 prefix；若两者都指定，则保留显式 prefix。默认不继承外部 ROS、Conda 的 Python 搜索路径，也不默认使用现场的 `toolkit/.deps`。

例如使用已有环境与单独构建的 XR 原生库：

```bash
TELEOP_ENV_PREFIX=/absolute/path/to/venv TELEOP_XR_LIB=/absolute/path/to/xr/lib ./teleop.sh --help
```

`run_in_env.sh` 的工作目录为本仓库；`teleop.sh` 保留调用者工作目录，因此相对 `--config`、`--output` 按调用位置解释。未传 `--config` 时，工具包使用本仓库的 `toolkit/config.yaml`。

## PC Service 与 PICO 端应用

Python SDK 只读取 PC Service，不能替代服务和头显程序。按官方说明分别安装：

- [XRoboToolkit PC Service 发布](https://github.com/XR-Robotics/XRoboToolkit-PC-Service/releases)：选择适合 Ubuntu 22.04 / x86_64 的版本；现场使用过 PC Service 1.0.0。
- [XRoboToolkit Unity Client](https://github.com/XR-Robotics/XRoboToolkit-Unity-Client)：按对应说明安装 PICO 端程序。
- [XRoboToolkit 官方项目](https://github.com/XR-Robotics)：核对匹配版本及连接设置。

现场运行时启动 PC Service，在头显端连接电脑的服务地址，并开启客户端数据发送（Send）。头显与电脑需要互通，电脑与机械臂控制器也需要可用路由。SDK 日志中的 `127.0.0.1:60061` 是本机服务地址，不是机械臂 IP。输入为零或时间戳停更时，应检查发送开关、服务连接和追踪状态；不能据此断定 Python 依赖安装失败。

本仓库不分发 PC Service 的 Qt 运行库、SDK 二进制或头显安装包。

## 离线检查与现场配置

依赖和 XR 绑定准备完成后，可在没有设备连接的情况下执行：

```bash
python -m pip check
./teleop.sh --help
./teleop.sh verify --report /tmp/teleop-verification.json
./teleop.sh demo --dry-run --output /tmp/teleop-demo
```

`verify` 导入依赖、运行假设备及算法测试；`demo --dry-run` 使用合成输入、图像和机械臂反馈。这些命令不连接设备，模拟执行器计数不能当作真机动作或验收。通用 `verify` 的导入列表不包含 `pyrealsense2`，可以另做不创建 context/pipeline 的导入检查：

```bash
./run_in_env.sh python -c 'import pyrealsense2; import importlib.metadata; print(importlib.metadata.version("pyrealsense2"))'
```

`verify`对部分原生包仅报告 `installed`，不强制所有精确版本；`pip check`也不检查原生库搜索路径。用发行元数据核对各版本：

```bash
./run_in_env.sh python - <<'PY'
from importlib.metadata import version
for name in ("numpy", "PyYAML", "Pillow", "opencv-python-headless",
             "robotic-arm", "xrobotoolkit_sdk", "pyrealsense2"):
    print(name, version(name))
PY
```

准备硬件配置时，在仓库根目录复制模板：

```bash
cp toolkit/config.yaml toolkit/config.local.yaml
cp toolkit/config.recording-d435.yaml toolkit/config.recording-d435.local.yaml
```

本机文件使用被忽略的 `*.local.yaml` 命名，修改其中的 `robot.ip`、数据目录及现场参数。模板 IP `192.0.2.1` 是文档占位值；`axes_confirmed`、`emergency_stop_confirmed` 保持 `false`，工作空间未确认的范围保持 `null`。这些确认字段必须依据现场检查重新填写，不能为绕过校验直接改成 `true`。录制入口读取实际机械臂反馈，仍需要有效控制器 IP；离线模拟不需要。

依赖安装、离线测试及相机采集通过，各自只覆盖相应范围。物理停止超调、真实左键映射和图像与机械臂的物理时间对应，应按主记录中的待验证状态单独核实。
