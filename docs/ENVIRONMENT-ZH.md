# 环境与部署

[English](ENVIRONMENT.md) | 简体中文

本文说明面向 **Ubuntu 22.04、Linux x86_64、CPython 3.10** 的可复现软件安装流程。此流程不会初始化硬件、安装开机运动服务，也不提供现场配置。请在未激活 ROS 或 Conda 环境的终端中，从仓库根目录执行安装命令。

## 依赖分层

| 组件 | 固定版本／来源 |
|---|---|
| Python | CPython 3.10；原生绑定必须与其 ABI 匹配 |
| NumPy／PyYAML／Pillow | 2.2.6／6.0.3／12.3.0 |
| OpenCV headless | 4.12.0.88 |
| RealMan Python SDK | `robotic-arm==1.1.6` |
| XR Python 绑定 | 下文固定的源码提交，包版本为 1.0.2 |
| XR 原生客户端 | 下文固定的源码提交；先于 Python 绑定构建 |
| RealSense Python 绑定 | `pyrealsense2==2.59.1.11053`，使用对应平台且带哈希的 wheel |
| Python 构建工具 | 见 `toolkit/requirements-build.txt` |
| 系统运行／构建工具 | Git、支持 C++17 的编译器、CMake >=3.14、Python 头文件／venv、libusb、libudev |

Python 依赖按核心、图像编码、构建和 RealSense 分别存放在 requirements 文件中。固定的 OpenCV Python 3.10 构建要求 NumPy 2.x 且低于 2.3；这里固定的 NumPy 版本满足该要求。RealMan SDK 包含厂商算法库。当前控制流程不需要 Placo、URDF 资源或机械臂网格模型。

固定依赖版本并不等于锁定操作系统、固件、编译工具链或所有上游服务。一台主机安装成功，不能证明它与其它 Python ABI 或控制器固件兼容。

## 创建隔离环境

```bash
sudo apt update
sudo apt install -y git build-essential cmake python3.10 python3.10-venv python3.10-dev libusb-1.0-0 libudev1

/usr/bin/python3.10 -m venv .venv
source .venv/bin/activate
python -m pip install -r toolkit/requirements-build.txt
python -m pip install -r requirements.txt
```

使用该环境自身的 `python -m pip`。不要把已有计算机的环境目录复制进仓库或提交到 Git。可以通过下文启动器的环境变量选择已有环境，安装本项目不要求删除它们。

## 构建 XR 客户端与 Python 绑定

使用以下固定提交构建两个上游组件：

- [Python 绑定：c64ccf6acd577a333e03b66fafe8efeeceb511b1](https://github.com/XR-Robotics/XRoboToolkit-PC-Service-Pybind/tree/c64ccf6acd577a333e03b66fafe8efeeceb511b1)
- [原生客户端：85bac4dbc1fd5cef42c74a160d9c30aa3491f122](https://github.com/XR-Robotics/XRoboToolkit-PC-Service/tree/85bac4dbc1fd5cef42c74a160d9c30aa3491f122)

运行时使用从源码构建的绑定；任意安装更新的 PyPI 包，不能视为等价部署。激活 `.venv` 后，从仓库根目录开始执行：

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

任何构建命令失败时，应先停止并排查，再安装绑定。这些命令构建的是原生客户端库，不是 Qt PC Service；它们不调用上游的环境创建脚本，环境由部署者自行管理。

保留 `third_party_src/XRoboToolkit-PC-Service-Pybind/lib/`，运行时仍需要访问原生库。应在目标计算机重新构建，不要直接复制可能带有其它计算机绝对 RUNPATH 的扩展或 wheel。源码目录及所有生成的二进制文件均被 Git 忽略。

## 安装 RealSense 支持

针对上述平台和 Python ABI 执行：

```bash
python -m pip install --require-hashes --no-deps -r toolkit/requirements-realsense.txt
```

该 requirement 会用以下哈希校验官方 `pyrealsense2-2.59.1.11053-cp310-cp310-manylinux1_x86_64.whl`：

```text
0e65f451c67a76c47bb340dd8536067cec7f454d7170f1b9bf97105795291f38
```

不要把这一条带哈希的依赖合并到其它未带哈希的安装命令中，并据此认为整个依赖树都已被哈希锁定。其它 ABI 或架构应选择对应的[官方发行文件](https://pypi.org/project/pyrealsense2/2.59.1.11053/#files)，核验它自己的 SHA256，再调整 requirement 文件。

wheel 包含原生 RealSense 代码，但仍需要 libusb／libudev 和设备访问权限。按[官方 Linux 说明](https://github.com/realsenseai/librealsense/blob/master/doc/distribution_linux.md)安装合适的 udev 规则。导入成功不代表 USB 3 连接、所需流配置或设备权限已经可用。不要通过以 root 身份运行机械臂控制程序来绕过相机权限问题。

## 安装并连接外部 XR 应用

从上游安装相互兼容的版本：

- [XRoboToolkit PC Service 发行版](https://github.com/XR-Robotics/XRoboToolkit-PC-Service/releases)
- [XRoboToolkit Unity 客户端](https://github.com/XR-Robotics/XRoboToolkit-Unity-Client)

核对 PICO4U 支持情况及 PC Service／客户端的版本组合。启动服务，连接头显，并开启输入发送。机械臂控制器和 XR 传输仅应允许预定部署网络访问。本仓库不会配置服务身份认证、防火墙规则、路由转发或远程访问网关。

SDK 的本机服务端点与 `robot.ip` 是两个不同地址；出现服务已连接消息，不能证明追踪数据有效或机械臂通信正常。零值／默认位姿、时间戳停更和未开启发送等情况，都应在运动前排查。避免同时启动多个 XR 反馈客户端。

## 启动器环境

启动器默认使用仓库内的 `.venv`。它们仅为子进程清除继承的 ROS／Conda Python 搜索路径，不修改登录 shell。

| 变量 | 行为 |
|---|---|
| `TELEOP_ENV_PREFIX` | Python 环境前缀；默认为仓库 `.venv` |
| `TELEOP_PYTHON` | 显式指定解释器；未指定时使用 `$TELEOP_ENV_PREFIX/bin/python` |
| `TELEOP_XR_LIB` | 原生客户端库目录；默认为仓库 `third_party_src/XRoboToolkit-PC-Service-Pybind/lib` |
| `TELEOP_EXTRA_PYTHONPATH` | 可选的显式额外模块路径，用冒号分隔 |

仅设置 `TELEOP_PYTHON` 时，根据其所在 `bin` 目录的父目录推导环境前缀；同时设置这两个变量时，保留显式前缀。覆盖路径应使用绝对路径。`.env.example` 说明了这些变量，启动器不会自动加载 `.env`。

```bash
TELEOP_ENV_PREFIX=/path/to/environment TELEOP_XR_LIB=/path/to/native/lib ./teleop.sh --help
```

`run_in_env.sh` 从仓库根目录运行；`teleop.sh` 在解释相对 CLI 路径时保留调用者的目录。YAML 中的路径按相应字段规定，相对于配置文件解析；生成的全功能配置会保留绝对的录制和恢复路径。

## 无设备验证安装

```bash
python -m pip check
./teleop.sh --help
./teleop.sh verify --report /tmp/teleop-verification.json
./teleop.sh demo --dry-run --output /tmp/teleop-demo
./run_in_env.sh python -c 'import pyrealsense2'
```

排查版本不一致时，可以核对已安装包的发行元数据：

```bash
./run_in_env.sh python - <<'PY'
from importlib.metadata import version
for name in ("numpy", "PyYAML", "Pillow", "opencv-python-headless",
             "robotic-arm", "xrobotoolkit_sdk", "pyrealsense2"):
    print(name, version(name))
PY
```

`verify` 检查导入并执行回归测试，不会强制核验每个发行包版本或检查全部原生加载路径。`pip check` 验证 Python 依赖元数据，不验证控制器固件或 USB 访问。进行现场检查前请阅读[验证范围](VALIDATION-ZH.md)，本地模板的配置方法见[README](../README-ZH.md)。

## 部署问题排查

| 现象 | 优先检查 |
|---|---|
| 找不到解释器或模块 | `.venv`、选定的 `TELEOP_PYTHON`、依赖是否安装到该解释器 |
| 找不到 XR 原生库 | 原生构建是否完成、是否保留 `lib/`、`TELEOP_XR_LIB` 和 ABI 是否匹配 |
| SDK 已连接但没有新鲜输入 | 头显发送、PC Service／客户端兼容性、追踪状态、是否有其它 XR 客户端 |
| 相机可导入但无法采集 | USB 3 连接、udev 权限、请求的流配置、是否有其它进程占用设备 |
| 真实运动配置校验失败 | 本地地址、相关确认字段、工作空间策略、恢复配置路径 |
| 机械臂保持或会话退出 | 已记录的停止／跟踪／SDK 错误；下一轮会话前先恢复有效反馈 |

不要把失败的收尾／停止请求视为物理停止成功。离线测试不能证明已恢复丢失的设备连接。
