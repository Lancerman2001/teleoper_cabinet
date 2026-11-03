# Environment and deployment

English | [简体中文](ENVIRONMENT-ZH.md)

This document describes a reproducible software installation for **Ubuntu 22.04, Linux x86_64, CPython 3.10**. It does not initialize hardware, install a boot-time motion service, or supply site configuration. Run installation commands from the repository root in a terminal without an active ROS or Conda environment.

## Dependency layers

| Component | Pinned value / source |
|---|---|
| Python | CPython 3.10; native bindings must match its ABI |
| NumPy / PyYAML / Pillow | 2.2.6 / 6.0.3 / 12.3.0 |
| OpenCV headless | 4.12.0.88 |
| RealMan Python SDK | `robotic-arm==1.1.6` |
| XR Python binding | Pinned source commit below, package version 1.0.2 |
| XR native client | Pinned source commit below; build before the binding |
| RealSense Python binding | `pyrealsense2==2.59.1.11053`, platform-specific hashed wheel |
| Python build tools | See `toolkit/requirements-build.txt` |
| System runtime/build tools | Git, a C++17 compiler, CMake >=3.14, Python headers/venv, libusb, libudev |

The Python dependencies are split into core, image encoding, build, and RealSense requirement files. OpenCV's pinned Python 3.10 build requires NumPy 2.x below 2.3; the pinned NumPy value is compatible. The RealMan SDK includes the vendor algorithm library. The current control path does not require Placo, URDF assets, or robot meshes.

Pins do not lock the operating system, firmware, compiler toolchain, or every upstream service. A successful installation on one host does not prove compatibility with another Python ABI or controller firmware.

## Create an isolated environment

```bash
sudo apt update
sudo apt install -y git build-essential cmake python3.10 python3.10-venv python3.10-dev libusb-1.0-0 libudev1

/usr/bin/python3.10 -m venv .venv
source .venv/bin/activate
python -m pip install -r toolkit/requirements-build.txt
python -m pip install -r requirements.txt
```

Use the environment's own `python -m pip`. Do not copy an existing machine's environment directory into the repository or commit it. Existing environments can be selected through the launcher variables described below; installation does not require deleting them.

## Build the XR client and Python binding

Build both upstream components from the fixed commits:

- [Python binding: c64ccf6acd577a333e03b66fafe8efeeceb511b1](https://github.com/XR-Robotics/XRoboToolkit-PC-Service-Pybind/tree/c64ccf6acd577a333e03b66fafe8efeeceb511b1)
- [Native client: 85bac4dbc1fd5cef42c74a160d9c30aa3491f122](https://github.com/XR-Robotics/XRoboToolkit-PC-Service/tree/85bac4dbc1fd5cef42c74a160d9c30aa3491f122)

The runtime uses the source-built binding; installing an arbitrarily newer PyPI package is not an equivalent deployment. With `.venv` active, start in this repository's root:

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

Stop at a failed build command and diagnose it before installing the binding. These commands build the native client library, not the Qt PC Service. They avoid the upstream environment-creation scripts and leave environment ownership with the deployer.

Retain `third_party_src/XRoboToolkit-PC-Service-Pybind/lib/`. The native library must remain available at runtime. Rebuild on the target machine rather than copying an extension or wheel with another machine's absolute RUNPATH. The source directory and all generated binaries are ignored by Git.

## Install RealSense support

For the specified platform and Python ABI:

```bash
python -m pip install --require-hashes --no-deps -r toolkit/requirements-realsense.txt
```

The requirement verifies the official `pyrealsense2-2.59.1.11053-cp310-cp310-manylinux1_x86_64.whl` against:

```text
0e65f451c67a76c47bb340dd8536067cec7f454d7170f1b9bf97105795291f38
```

Do not merge this single hashed requirement into an otherwise unhashed installation and assume the whole dependency tree has become hash-locked. For another ABI or architecture, select the corresponding [official release file](https://pypi.org/project/pyrealsense2/2.59.1.11053/#files), verify its own SHA256, and adapt the requirement file.

The wheel includes native RealSense code and still needs libusb/libudev and device access permissions. Install appropriate udev rules using the [official Linux instructions](https://github.com/realsenseai/librealsense/blob/master/doc/distribution_linux.md). A successful import does not prove that a USB 3 link, requested stream profile, or device permission is available. Do not run the robot-control program as root to bypass a camera permission issue.

## Install and connect external XR applications

Install compatible versions from upstream:

- [XRoboToolkit PC Service releases](https://github.com/XR-Robotics/XRoboToolkit-PC-Service/releases)
- [XRoboToolkit Unity client](https://github.com/XR-Robotics/XRoboToolkit-Unity-Client)

Confirm PICO4U support and the PC Service/client version pairing. Start the service, connect the headset, and enable its input sending. Keep the robot controller and XR transport reachable only from the intended deployment network. This repository does not configure service authentication, firewall rules, router forwarding, or a remote-access gateway.

The SDK's localhost service endpoint is separate from `robot.ip`; a service connection message does not prove valid tracking or robot communication. Zero/default poses, stalled timestamps, and disabled sending must be investigated before motion. Avoid simultaneous XR feedback clients.

## Launcher environment

The launchers default to this repository's `.venv`. They remove inherited ROS/Conda Python search paths for their child process, without changing the login shell.

| Variable | Behavior |
|---|---|
| `TELEOP_ENV_PREFIX` | Python environment prefix; default: repository `.venv` |
| `TELEOP_PYTHON` | Explicit interpreter; otherwise `$TELEOP_ENV_PREFIX/bin/python` |
| `TELEOP_XR_LIB` | Native client library directory; default: repository `third_party_src/XRoboToolkit-PC-Service-Pybind/lib` |
| `TELEOP_EXTRA_PYTHONPATH` | Optional explicit extra module paths, separated by colons |

When only `TELEOP_PYTHON` is set, its `bin` parent determines the prefix. Setting both variables retains the explicit prefix. Use absolute paths for overrides. `.env.example` documents the variables; launchers do not automatically source `.env`.

```bash
TELEOP_ENV_PREFIX=/path/to/environment TELEOP_XR_LIB=/path/to/native/lib ./teleop.sh --help
```

`run_in_env.sh` runs from the repository root. `teleop.sh` preserves the caller's directory when interpreting relative CLI paths. Paths stored in YAML are resolved relative to that configuration file where specified; generated full-function profiles retain absolute recording/recovery paths.

## Verify the installation without devices

```bash
python -m pip check
./teleop.sh --help
./teleop.sh verify --report /tmp/teleop-verification.json
./teleop.sh demo --dry-run --output /tmp/teleop-demo
./run_in_env.sh python -c 'import pyrealsense2'
```

Check installed distribution metadata when diagnosing a version mismatch:

```bash
./run_in_env.sh python - <<'PY'
from importlib.metadata import version
for name in ("numpy", "PyYAML", "Pillow", "opencv-python-headless",
             "robotic-arm", "xrobotoolkit_sdk", "pyrealsense2"):
    print(name, version(name))
PY
```

`verify` checks imports and runs regression tests; it does not enforce every distribution pin or inspect all native loader paths. `pip check` validates Python dependency metadata, not controller firmware or USB access. See [VALIDATION.md](VALIDATION.md) before proceeding to site checks and [README.md](../README.md#local-configuration) for local templates.

## Deployment troubleshooting

| Symptom | First checks |
|---|---|
| Interpreter or module missing | `.venv`, selected `TELEOP_PYTHON`, dependencies installed into that interpreter |
| Native XR library missing | Native build completed, `lib/` retained, `TELEOP_XR_LIB` and ABI match |
| Connected SDK but no fresh input | Headset sending, PC Service/client compatibility, tracking, another XR client |
| Camera import works but capture fails | USB 3 connection, udev access, requested profiles, another process holding the device |
| Live validation fails | Local address, relevant confirmation fields, workspace policy, restore-profile path |
| Arm holds or session exits | Recorded stop/tracking/SDK error; restore valid feedback before another session |

Do not treat a failed cleanup/stop request as a successful physical stop. Offline tests cannot establish recovery of a lost device connection.
