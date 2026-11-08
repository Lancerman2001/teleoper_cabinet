# PICO4U Teleoperation and RealSense Recording

English | [简体中文](README-ZH.md)

**This checkout contains v1.1.0-preview.1.** v1.0.1 remains the recommended stable release. General installation and existing features below follow the stable guide; this checkout adds stop controls. Read the [preview guide](docs/PREVIEW-1.1.0.md) before operating it.

English is the default documentation language. Simplified Chinese counterparts use the `-ZH.md` suffix, with language links at the top of each page.

Relative Cartesian teleoperation for a six-axis RealMan arm, optional joystick fine control, independent gripper commands, and local recording from one RealSense D435/D435i. The right controller operates the robot; the left controller selects the control mode and records RGB, depth, or both alongside measured joint states.

## Versions and downloads

**Recommended stable release: [v1.0.1](https://github.com/Lancerman2001/teleoper_cabinet/releases/tag/v1.0.1)**. Default `main` retains the v1.0.1 functional code; this page continues to describe its installation and operation. [Latest release](https://github.com/Lancerman2001/teleoper_cabinet/releases/latest) points to **v1.1.0-preview.1**, pending physical validation. Downloads require access to this private repository.

| Version | Download | Changes |
|---|---|---|
| **v1.0.1 — Recommended stable** | [Source ZIP](https://github.com/Lancerman2001/teleoper_cabinet/releases/download/v1.0.1/teleoper_cabinet-1.0.1.zip) | Confirmed speed profiles, continuous World Z, reversed J6 mapping, unlimited and 60 s entries |
| **v1.1.0-preview.1 — Preview · Latest** | [Preview source ZIP](https://github.com/Lancerman2001/teleoper_cabinet/releases/download/v1.1.0-preview.1/teleoper_cabinet-1.1.0-preview.1.zip) · [Release notes](https://github.com/Lancerman2001/teleoper_cabinet/releases/tag/v1.1.0-preview.1) | Stop buttons, separate small-step J4 retreat, haptics receiver source; hardware and APK validation pending |
| v1.0.0 | [Original source ZIP](https://github.com/Lancerman2001/teleoper_cabinet/releases/download/v1.0.0/teleoper_cabinet-1.0.0.zip) · [Release](https://github.com/Lancerman2001/teleoper_cabinet/releases/tag/v1.0.0) | Original published baseline, preserved at its existing commit |

Preview features live on the separate [preview/1.1.0 branch](https://github.com/Lancerman2001/teleoper_cabinet/tree/preview/1.1.0); see its [feature and validation guide](https://github.com/Lancerman2001/teleoper_cabinet/blob/preview/1.1.0/docs/PREVIEW-1.1.0.md). To support a Preview title plus Latest, GitHub's native prerelease flag is off. Product status remains Preview; formal v1.1.0 has not been released.
The official ZIP defaults to **no total motion-duration limit** and also includes the optional 60 s profile. The earlier v1.0.1 snapshot is archived as [v1.0.1-preview.1](https://github.com/Lancerman2001/teleoper_cabinet/releases/tag/v1.0.1-preview.1); v1.0.0 remains unchanged.

See [CHANGELOG.md](CHANGELOG.md) for changes and validation limits. Release tags are fixed snapshots; main currently retains the stable functional code.

## Requirements and installation

The supported deployment target is **Ubuntu 22.04, Linux x86_64, and CPython 3.10**. Native SDKs must match the Python ABI and operating system. Install the external PC Service and headset application separately.

| Layer | Requirement |
|---|---|
| System | Git, a C++17 compiler, CMake 3.14 or newer, Python development headers and `venv`, libusb, libudev |
| Python runtime | NumPy 2.2.6, PyYAML 6.0.3, Pillow 12.3.0, `robotic-arm` 1.1.6 |
| Image encoding | `opencv-python-headless` 4.12.0.88 |
| XR input | XRoboToolkit native client and Python binding, built from the pinned sources in [ENVIRONMENT.md](docs/ENVIRONMENT.md#build-the-xr-client-and-python-binding) |
| Camera | `pyrealsense2` 2.59.1.11053, using the platform-specific hashed wheel requirement |
| External applications | Compatible XRoboToolkit PC Service and PICO client; validate their versions together |
| Hardware | Supported RealMan controller, PICO4U, and optional D435/D435i on USB 3 with device access permissions |

From a new terminal without an active ROS or Conda environment, clone this repository and enter its root directory. Then install:

```bash
sudo apt update
sudo apt install -y git build-essential cmake python3.10 python3.10-venv python3.10-dev libusb-1.0-0 libudev1

/usr/bin/python3.10 -m venv .venv
source .venv/bin/activate
python -m pip install -r toolkit/requirements-build.txt
python -m pip install -r requirements.txt
```

Next, [build the XR native client and binding](docs/ENVIRONMENT.md#build-the-xr-client-and-python-binding), and install the RealSense wheel separately:

```bash
python -m pip install --require-hashes --no-deps -r toolkit/requirements-realsense.txt
```

The RealSense hash is specific to the CPython 3.10 Linux x86_64 wheel. Other platforms require their own verified wheel and hash. Python imports do not establish that USB permissions, the camera, the PC Service, or robot communication work.

The repository does not include virtual environments, SDK binaries, PC Service installers, headset packages, site configurations, or calibration data. Detailed source-build instructions, interpreter overrides, and USB setup are in [ENVIRONMENT.md](docs/ENVIRONMENT.md).

## Deployment boundaries

This is a local robot control tool, not a web application or an authenticated remote-control service. It does not provide user accounts, an authentication gateway, or an internet-facing control API. Keep the robot controller and XR transport on a controlled network; do not expose vendor services to the public internet or assume that a trusted local connection supplies authentication.

Published configurations use a documentation-only address, no camera identifier, and **unconfirmed site settings**. Real motion requires a local configuration, `--enable-motion`, and a terminal confirmation of **`OK`**, ignoring letter case. No launcher types this confirmation or starts motion at boot. Read-only commands can still connect to hardware; they are distinct from the offline commands below.

This software is not a certified safety system. Software limits, a successful SDK return, and virtual tests do not establish physical stopping performance, collision avoidance, or a safe workspace. Verify the physical emergency stop, coordinate directions, tool setup, and stopping response at the deployment site before enabling motion.

## Offline verification

These commands do not connect to real hardware:

```bash
python -m pip check
./teleop.sh --help
./teleop.sh verify --report /tmp/teleop-verification.json
./teleop.sh demo --dry-run --output /tmp/teleop-demo
./run_in_env.sh python -c 'import pyrealsense2'
```

`verify` runs simulated devices and SDK-boundary tests. `demo --dry-run` uses synthetic inputs and images and requires zero actuator transmissions. It does not test the actual VR, camera, or robot links. See [VALIDATION.md](docs/VALIDATION.md) for the validation scope and deployment checks.

## Local configuration

Copy the templates before entering any site details. Files ending in `.local.yaml` are excluded from Git.

```bash
cp toolkit/config.yaml toolkit/config.local.yaml
cp toolkit/config.normal-restore.yaml toolkit/config.normal-restore.local.yaml
cp toolkit/config.full-function.template.yaml toolkit/config.full-function.local.yaml
cp toolkit/config.full-function.unlimited.yaml toolkit/config.full-function.unlimited.local.yaml
cp toolkit/config.full-function.60s.yaml toolkit/config.full-function.60s.local.yaml
cp toolkit/config.gripper-startup-ab.yaml toolkit/config.gripper-startup-ab.local.yaml
cp toolkit/config.recording-d435.yaml toolkit/config.recording-d435.local.yaml
```

| Template | Purpose |
|---|---|
| `config.yaml` | General control configuration; motion is blocked until site checks are complete |
| `config.normal-restore.yaml` | Non-one-shot recovery profile referenced by a full-function local configuration |
| `config.full-function.template.yaml` | Default full-function profile, with no total motion-duration limit |
| `config.full-function.unlimited.yaml` | Explicit unlimited-duration entry, with the same startup and stop checks |
| `config.full-function.60s.yaml` | Same control parameters, with a 60 s budget starting at the first Grip motion |
| `config.gripper-startup-ab.yaml` | Gripper-only cold-start procedure; all arm control is disabled |
| `config.recording-d435.yaml` | Camera recording with read-only robot feedback |

Edit each local configuration that you will use:

- Set `robot.ip`, port, model, output directory, and optional camera serial for the deployment. Relative recording paths are resolved against the configuration file's directory.
- Set the full-function profile's `control.one_shot_restore_config` to the non-one-shot local recovery profile. The supplied relative name is `config.normal-restore.local.yaml` in the same directory.
- Check active work/tool frames and controller limits. Confirm controller axes with read-only input inspection, then verify actual robot directions at low speed.
- Complete the physical emergency-stop check before setting `safety.emergency_stop_confirmed`. Set axis confirmation fields only after their corresponding checks.
- The general profile also needs a verified finite Cartesian workspace before arm motion. The full-function trial explicitly uses no Cartesian workspace box and an unlimited total motion budget; its joint, tracking, input, and stop checks still apply. Use that trial profile only after reviewing the actual operating area and those choices.

Do not set confirmation flags solely to silence a validation error. The published templates intentionally fail live-motion validation until configured.

## Run the system

### 1. Connect and inspect

Start the compatible PC Service, connect the PICO application, and enable input sending. Confirm the computer can reach the robot controller. Run one XR feedback client at a time.

```bash
# Robot and gripper feedback only; no VR input or actuator writes.
./teleop.sh --config "$PWD/toolkit/config.local.yaml" status

# Controller inputs only; no robot or camera connection.
./teleop.sh --config "$PWD/toolkit/config.full-function.local.yaml" motion-inputs --seconds 30

# Robot and VR feedback with target calculation; no actuator writes.
./teleop.sh --config "$PWD/toolkit/config.local.yaml" dry-run
```

The last command connects to real devices. Use `demo`, not `dry-run`, when the hardware is unavailable.

### 2. Initialize the gripper if needed

The full-function template enables `control.gripper_startup_in_teleop`. Full teleoperation waits for gripper preparation on the same VR connection: ready feedback passes automatically; otherwise use a fresh A press when prompted. A can restore 12 V only, in which case release and press A again to initialize/open. B remains inactive until ready. No arm targets are sent during this phase, and no power or jaw command is issued without the operator's A press.

The standalone gripper-only procedure remains available for diagnostics. Use its ignored local configuration, fill the controller address, and complete its emergency-stop confirmation after the physical check. Keep `control.arm_enabled: false` and the gripper travel area clear.

```bash
./gripper_ab.sh --config "$PWD/toolkit/config.gripper-startup-ab.local.yaml" --enable-motion
```

Enter `OK`, release A/B, and wait for fresh input. A can restore tool power or initialize/open the gripper; B remains inactive until ready feedback is confirmed. If A restores 12 V only, press A again after the program reports that initialization is required. Busy requests are not queued. This procedure sends no arm targets, alignment, homing, or arm-stop commands.

### 3. Start full-function teleoperation

After completing the local checks:

```bash
# Validate and create a fresh profile without starting device IO.
./full_test.sh --template "$PWD/toolkit/config.full-function.local.yaml" --prepare-only

# Create another fresh profile, then wait for the operator's OK confirmation.
./full_test.sh --template "$PWD/toolkit/config.full-function.local.yaml"
```

`--prepare-only` uses the same live-configuration validation, so it also requires completed site confirmations. It does not initialize hardware or consume the profile.

Choose an explicit entry after configuring its local profile. `full_test.sh` uses the unlimited template by default. The wrappers do not silently select or confirm a local configuration; pass its path as shown.

```bash
# Unlimited total duration; startup admission and stop protections remain enabled.
./teleop_unlimited.sh --template "$PWD/toolkit/config.full-function.unlimited.local.yaml" --prepare-only
./teleop_unlimited.sh --template "$PWD/toolkit/config.full-function.unlimited.local.yaml"

# Optional 60-second motion budget, including pauses and mode switches.
./teleop_60s.sh --template "$PWD/toolkit/config.full-function.60s.local.yaml"
```

Each run creates a unique configuration under `toolkit/runs/` and a terminal log under `logs/`. One-shot consumption markers prevent reuse of an already claimed profile. Keep a profile and its marker together; use the launcher again rather than deleting a marker. Concurrent launches through the same output directory are rejected by a process lock.

Release all controls when prompted. In coarse mode, press and release the right Trigger to align, then hold the right **side Grip** to move. The front Trigger is not the motion permit. Finish a session by releasing the right Grip, waiting for stopping confirmation, then pressing Ctrl+C. Stop and investigate any feedback, stopping, or SDK error before resuming.

The direct general-control entry remains available:

```bash
./teleop.sh --config "$PWD/toolkit/config.local.yaml" run --enable-motion
```

It uses that local profile's features and budget; it does not automatically enable the full-function trial.

## Controller mapping

| Input | Function |
|---|---|
| Right Trigger | Moving / Grip held / stopping: stop and latch; idle and unlocked: align; latched: reset only after explicit release and confirmed stopping |
| Left stick click | Stop, confirm and save before exit; software stopping, not hardware emergency stop |
| Right stick click | Prepare recovery in the separate wrist experiment; a subsequent new Grip press starts execution |
| Right side Grip held | Motion permit; coarse mode follows relative hand pose, fine mode follows the sticks |
| Right Grip released | Stop the arm and end the current motion segment |
| Right A / B | Open / close the gripper, independent of alignment and Grip after fresh inputs are armed |
| Left physical Y | Switch coarse/fine mode while Grip and Trigger are released, both sticks are centered, and the stop gate is clear |
| Right stick left / right, fine mode | Negative J6 / positive J6; verify the apparent clockwise direction from your operating viewpoint |
| Right stick up / down, fine mode | Current Arm_Tip +Z / -Z |
| Left stick left / right, fine mode | Current Arm_Tip -Y / +Y in the supplied sign convention; verify locally |
| Left stick up / down, fine mode | World +Z / -Z, transformed into the active work frame |
| Left Grip | While idle, hold for 1 s with fresh input, then release all left controls to start an episode |
| Left Trigger | Finish and save the current episode |
| Left X | Cycle RGB -> depth -> RGB+depth -> RGB, while idle |

Fine mode selects the largest absolute X/Y component **per stick** on every frame. Exact ties retain the prior axis. Two sticks can each contribute one component; combined translation has one total norm limit. Pure right-stick X changes only J6 after FK checks. Rotation combined with translation uses one IK plan and can move other joints. Fine motion ignores hand-pose displacement but still requires valid, fresh XR input.

Stick center requests a stop. Fine-mode re-engagement with Grip held requires stopping confirmation and fresh centered stick samples; a Grip-release stop requires an actual post-stop Grip release. Switching back to coarse mode requires a new Trigger alignment.

## Motion limits and stopping

The formal profiles use these **command limits**:

| Limit | Coarse following | Joystick mode |
|---|---:|---:|
| Cartesian translation | 60 mm/s | 80 mm/s |
| Cartesian orientation / J6 request | 18 deg/s | 30 deg/s |
| Each joint | 24 deg/s | 32 deg/s |
| Joint step at 50 Hz | 0.48 deg | 0.64 deg |

Translation gain is 0.7. Joystick input has a 0.15 deadzone and a linear response. Each stick selects one component; both sticks can combine. Configure coarse limits in `safety` and joystick limits in `control.fine`. IK, feedback and joint constraints can reduce actual speed.

Each motion-enabled launch first limits following to 20 mm/s, 6 deg/s and a 10 mm / 1 deg requested range. Establish alignment with right Trigger, make a small right-Grip motion, then release Grip. A matching fresh stop must be confirmed within 1 s with at most 1 deg of joint-feedback drift. Only a later real Grip release unlocks the configured rates and joystick mode. A failed startup check ends the run; it does not loosen the existing 2 s stopping deadline. These are software diagnostic conditions, not certified physical stopping limits.

Joystick command lead has a hard bound of 5 mm / 3 deg. Planning starts limiting at 80% of that bound (4 mm / 2.4 deg). Near the planning bound, `wait_for_feedback` repeats the last validated joint target without advancing it; held input resumes movement after feedback catches up. Continuous waiting for 1 s, an exceeded hard bound, Grip release, neutral input, invalid input, tracking, workspace or joint failures still invoke the corresponding stop/hold path. The lead bound is a target-to-feedback difference, not a total World Z travel limit.

Input timeout remains 200 ms, the joint-limit margin 10 deg, the tracking-error bound 5 deg, and the normal stop-confirmation deadline 2 s. Stop handling inhibits further arm targets and does not append CANFD position-hold targets. Independent fresh feedback must pass the stability checks before rearm.

The unlimited entry has `unlimited_motion_budget: true` and `motion_budget_s: null`; it removes only the total-duration budget. The 60 s entry has the same rates, directions and protections, with one budget shared across motion, pauses and mode switches. On expiry it stops new targets but keeps recording diagnostics until the operator exits. Release Grip, wait for stopping confirmation, then press Ctrl+C to finish either entry.

## Camera and robot-state recording

Recording starts in idle mode. Starting the program, a short left Grip pulse, or holding Grip without the final release does not start an episode. Disconnection, invalid/stale input, or conflicting left controls cancels a pending start gesture. Left Trigger stops an active episode immediately. Session diagnostic logs are separate from manually started image episodes.

One D435/D435i can record `rgb`, `depth`, or `rgbd`. Each observable new VR input connection defaults to RGB; normal episode completion preserves the selected mode. X changes the mode once per fresh press while idle. Startup/recording/saving lock the selection. Input discontinuities can finish an episode as incomplete. Extremely short reconnects with continuous timestamps may not be distinguishable from the SDK's cached stream.

```bash
# Camera recording and robot feedback only; no arm or gripper actuation.
./record_d435.sh --config "$PWD/toolkit/config.recording-d435.local.yaml"
```

RGB is JPEG; raw Z16 depth is lossless 16-bit PNG with `depth_scale` in the metadata. The default request is 640x480 at 30 FPS; the negotiated profiles are recorded. RGB and depth are not automatically aligned or filtered.

Each episode contains `episode.json`, `events.jsonl`, `states.jsonl`, `frames.jsonl`, and the selected image folders. Robot records include all six measured joint angles, adjacent measured increments, increments from the first valid state, and available command increments. Invalid gaps reset the adjacent-delta baseline and remain explicit rather than inventing continuity.

Robot read intervals and camera device/receive timestamps are related using the PC monotonic clock and bounded state pairing. This is an estimate, not hardware synchronization or a known exposure-time calibration. Camera intrinsics and factory depth-to-RGB extrinsics do not supply camera-to-robot hand-eye calibration. The implementation is local single-camera recording; multi-camera capture, ZED support, and live network video distribution are outside this release.

## Timestamp alignment for learning data

The host monotonic clock is the common software timebase. Records retain camera device timestamps and their mapped times, robot query start/end and midpoint estimates, VR source timestamps, SDK command-call intervals, and log availability/write times. These fields distinguish the sensor/control event estimate from when a row becomes available on disk. Joint states include measured TCP pose when available; angular velocity and controller-pose action labels are not automatically exported as training targets.

```bash
# Offline alignment of an existing episode; no device IO.
./teleop.sh align-episode /path/to/episode --fps 30
```

Alignment preserves raw files and creates `alignment.jsonl`, `training_index.jsonl`, `time_quality.json`, and `calibration_template.json` in a new output directory. A 30 Hz training index uses causally available images, bounded interpolation of measured joint states, and preceding command information. Joint interpolation requires valid bracketing samples with a gap of at most 50 ms; clock resets, invalid records, and long gaps stay rejected rather than being filled across.

This is software alignment, not exposure-level hardware synchronization. Without measured timestamp calibration supplied with `--calibration`, the quality report does not declare the episode ready for training. ACT/pi0 dataset conversion, task/success labels, and hand-eye calibration remain separate work.

## Repository layout and private data

| Path | Contents |
|---|---|
| `toolkit/teleop_toolkit/` | Control, SDK adapters, stopping, recording, and planning |
| `toolkit/tests/` | Offline regression and synthetic device tests |
| `toolkit/config*.yaml` | Generic configuration templates |
| `docs/` | Environment and validation guidance |
| `toolkit/runs/`, `toolkit/reports/`, `logs/`, `datasets/` | Generated local output, excluded from Git |

Keep local configurations, device addresses/serials, credentials, environment directories, datasets, logs, and consumption markers out of commits. Generated recordings can include images, controller motion, robot poses, and site configuration; review them before sharing. The repository includes no plaintext account store or default login credentials.

Before publishing a change, inspect the exact staged file list and diff, run the offline suite on the staged source tree, and check for secrets and machine-specific configuration. Do not upload the entire deployment directory. Third-party sources and license notices are listed in [THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md).

Run `./run_in_env.sh python scripts/check_release.py` for the publication allowlist, common-secret checks, and unconfirmed-template checks. This preflight supplements manual review; it cannot detect every possible disclosure.
