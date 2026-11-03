# 第三方来源与依赖说明

[English](THIRD_PARTY_NOTICES.md) | 简体中文

本文件记录上游归属、外部依赖和发布范围。本仓库未声明覆盖全部内容的整体许可证；以下第三方许可说明不扩大到项目自有代码或其他资产。本文仅提供中文说明，不修改任何许可条件；法律文本以对应的原始许可证和归属文件为准。

## XRoboToolkit 来源

旧项目保留的 XRoboToolkit 样例 MIT 许可证副本位于 [notices/XRoboToolkit-Sample-LICENSE.txt](notices/XRoboToolkit-Sample-LICENSE.txt)，原署名为 **Copyright (c) 2025 XR Robotics**。保留此归属文件，不将其解释为全部机械臂模型、网格或本仓库整体的授权声明。

本项目运行时通过外部安装的 XRoboToolkit Python 绑定读取输入。固定源码基线及其许可文件为：

| 组件 | 固定源码基线 | 上游许可／归属文件 |
|---|---|---|
| XRoboToolkit-PC-Service-Pybind | `c64ccf6acd577a333e03b66fafe8efeeceb511b1` | [MIT LICENSE](https://github.com/XR-Robotics/XRoboToolkit-PC-Service-Pybind/blob/c64ccf6acd577a333e03b66fafe8efeeceb511b1/LICENSE) |
| XRoboToolkit-PC-Service／原生客户端 SDK 来源 | `85bac4dbc1fd5cef42c74a160d9c30aa3491f122` | [Apache-2.0 LICENSE](https://github.com/XR-Robotics/XRoboToolkit-PC-Service/blob/85bac4dbc1fd5cef42c74a160d9c30aa3491f122/LICENSE)、[THIRD_PARTY_NOTICE.txt](https://github.com/XR-Robotics/XRoboToolkit-PC-Service/blob/85bac4dbc1fd5cef42c74a160d9c30aa3491f122/THIRD_PARTY_NOTICE.txt) |

构建步骤见[环境与部署说明](docs/ENVIRONMENT-ZH.md)。本次发布不包含上述仓库源码副本、其构建产物、PC Service Qt 运行库或头显 APK。安装者获取上游源码或发行包时，应保留原包的许可证与第三方归属文件；上游服务还包含 gRPC、OpenSSL 等组件，其归属以对应上游说明为准。

## Python 外部依赖

以下版本对应安装元数据及仓库 requirements 中的固定值。依赖通过独立环境安装，本仓库不附带这些包的 wheel、共享库或环境目录。

| 包与固定版本 | 上游许可说明 | 来源 |
|---|---|---|
| NumPy 2.2.6 | BSD-3-Clause；wheel 另有 OpenBLAS 等组件的许可说明 | [项目与发布](https://pypi.org/project/numpy/2.2.6/) |
| PyYAML 6.0.3 | MIT | [项目与发布](https://pypi.org/project/PyYAML/6.0.3/) |
| Pillow 12.3.0 | MIT-CMU；外部图像库另有归属说明 | [项目与发布](https://pypi.org/project/pillow/12.3.0/) |
| opencv-python-headless 4.12.0.88 | 包元数据为 Apache-2.0；发行包另附 `LICENSE-3RD-PARTY.txt` | [官方打包项目](https://github.com/opencv/opencv-python)、[发布](https://pypi.org/project/opencv-python-headless/4.12.0.88/) |
| robotic-arm 1.1.6 | PyPI／wheel METADATA 标为 MIT；所核对的 wheel 没有独立 LICENSE 文件，包含厂商原生库 | [官方发布包](https://pypi.org/project/robotic-arm/1.1.6/) |
| xrobotoolkit_sdk 源码版 1.0.2 | 绑定源码的 MIT LICENSE | 上表所列固定源码；此版本未在 PyPI 发布 |
| pyrealsense2 2.59.1.11053 | Apache-2.0 | [官方发布包](https://pypi.org/project/pyrealsense2/2.59.1.11053/)、[librealsense LICENSE](https://github.com/realsenseai/librealsense/blob/v2.59.1/LICENSE) |

依赖名称、版本或此表不能替代对应发行包内的完整许可证和第三方归属文件。若另行分发依赖二进制，应以实际分发的版本及其原始许可文件核查；本次发布仅引用外部安装依赖。

## 模型与旧资源范围

旧 `rml63_pico_teleop` 项目中存在从 XRoboToolkit 资源整理的 URDF 和网格。其资源说明记录了来源与修改情况，但没有提供所有模型资产的独立许可证明。本次发布不包含这些 URDF、STL、OBJ、DAE 或其他模型资源；当前工具包采用厂家 SDK 的离线算法，不需要这些资产或 Placo。

仅为了解按键与录制分工而参考的 [Quest3-Teleoperation](https://github.com/is-aHuan/Quest3-Teleoperation) 应与本项目实际实现区分：本项目保留右 Trigger 对齐、右 Grip 跟随和右 A／B 夹爪，左侧录制操作不引入该参考项目中的自动回初始姿态动作。此处为设计参考链接，不声明复制或重新授权其代码、模型或安装包。
