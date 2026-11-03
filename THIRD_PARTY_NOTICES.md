# Third-party sources and dependencies

English | [简体中文](THIRD_PARTY_NOTICES-ZH.md)

This document records upstream attribution, external dependencies, and the publication scope. The repository does not declare an overall license covering all its contents. The third-party notices below do not extend to project-owned code or other assets. Translated explanations do not change license terms; the original licenses and attribution documents remain authoritative legal texts.

## XRoboToolkit sources

A copy of the XRoboToolkit sample's MIT license retained by the legacy project is in [notices/XRoboToolkit-Sample-LICENSE.txt](notices/XRoboToolkit-Sample-LICENSE.txt), with the original attribution **Copyright (c) 2025 XR Robotics**. Preserve that attribution. It is not a statement that all robot models, meshes, or this repository as a whole share that license.

At runtime, this project reads input through an externally installed XRoboToolkit Python binding. The pinned source baselines and their license files are:

| Component | Pinned source baseline | Upstream license / notices |
|---|---|---|
| XRoboToolkit-PC-Service-Pybind | `c64ccf6acd577a333e03b66fafe8efeeceb511b1` | [MIT LICENSE](https://github.com/XR-Robotics/XRoboToolkit-PC-Service-Pybind/blob/c64ccf6acd577a333e03b66fafe8efeeceb511b1/LICENSE) |
| XRoboToolkit-PC-Service / native client SDK source | `85bac4dbc1fd5cef42c74a160d9c30aa3491f122` | [Apache-2.0 LICENSE](https://github.com/XR-Robotics/XRoboToolkit-PC-Service/blob/85bac4dbc1fd5cef42c74a160d9c30aa3491f122/LICENSE), [THIRD_PARTY_NOTICE.txt](https://github.com/XR-Robotics/XRoboToolkit-PC-Service/blob/85bac4dbc1fd5cef42c74a160d9c30aa3491f122/THIRD_PARTY_NOTICE.txt) |

Build instructions are in [docs/ENVIRONMENT.md](docs/ENVIRONMENT.md). This release does not include copies of those repositories, their build products, PC Service Qt runtime libraries, or headset APKs. Installers obtaining upstream source or release packages should retain the original licenses and third-party notices. The upstream service also includes components such as gRPC and OpenSSL; consult its corresponding notices for attribution.

## External Python dependencies

The following versions correspond to the installed-package metadata and pinned repository requirements. Dependencies are installed into an independent environment. This repository does not bundle their wheels, shared libraries, or environment directories.

| Package and pinned version | Upstream license information | Source |
|---|---|---|
| NumPy 2.2.6 | BSD-3-Clause; the wheel has additional notices for components such as OpenBLAS | [Project and release](https://pypi.org/project/numpy/2.2.6/) |
| PyYAML 6.0.3 | MIT | [Project and release](https://pypi.org/project/PyYAML/6.0.3/) |
| Pillow 12.3.0 | MIT-CMU; external image libraries have separate attribution | [Project and release](https://pypi.org/project/pillow/12.3.0/) |
| opencv-python-headless 4.12.0.88 | Package metadata identifies Apache-2.0; distributions also include `LICENSE-3RD-PARTY.txt` | [Official packaging project](https://github.com/opencv/opencv-python), [release](https://pypi.org/project/opencv-python-headless/4.12.0.88/) |
| robotic-arm 1.1.6 | PyPI / wheel METADATA identifies MIT; the inspected wheel has no standalone LICENSE file and includes vendor native libraries | [Official release package](https://pypi.org/project/robotic-arm/1.1.6/) |
| xrobotoolkit_sdk source build 1.0.2 | MIT LICENSE in the binding source | The pinned sources listed above; this version was not published on PyPI |
| pyrealsense2 2.59.1.11053 | Apache-2.0 | [Official release package](https://pypi.org/project/pyrealsense2/2.59.1.11053/), [librealsense LICENSE](https://github.com/realsenseai/librealsense/blob/v2.59.1/LICENSE) |

Dependency names, versions, and this table are not substitutes for the full licenses and third-party attribution files in the corresponding distributions. If redistributing dependency binaries separately, check the versions actually distributed and their original license files. This release only references externally installed dependencies.

## Models and legacy assets

The legacy `rml63_pico_teleop` project contained URDFs and meshes organized from XRoboToolkit resources. Its resource notes recorded sources and modifications but did not establish separate license evidence for every model asset. This release includes none of those URDF, STL, OBJ, DAE, or other model resources. The current toolkit uses the vendor SDK's offline algorithms and does not require those assets or Placo.

The [Quest3-Teleoperation](https://github.com/is-aHuan/Quest3-Teleoperation) repository was consulted only for controller-button and recording-role ideas and should be distinguished from this implementation. This project retains right Trigger alignment, right Grip following, and right A/B gripper control. Left-controller recording operations do not introduce the reference project's automatic return-to-initial-pose action. The link is a design reference, not a claim to copy or relicense its code, models, or installers.
