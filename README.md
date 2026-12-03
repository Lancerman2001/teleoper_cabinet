# PICO4U Teleoperation and RealSense Recording

English | [简体中文](README-ZH.md)

**v1.1.2 starts teleoperation from the arm's current pose.** It supports a six-axis RealMan arm, joystick fine control, gripper operation, and multi-camera RealSense RGB and depth recording. Downloads require access to this private repository.

## Versions and downloads

| Version | Download | Summary |
|---|---|---|
| **v1.1.2 — Latest** | [Source ZIP](https://github.com/Lancerman2001/teleoper_cabinet/archive/refs/tags/v1.1.2.zip) · [Release](https://github.com/Lancerman2001/teleoper_cabinet/releases/tag/v1.1.2) | Start from the current pose and use left Grip to return home |
| v1.1.1 — Previous stable | [Source ZIP](https://github.com/Lancerman2001/teleoper_cabinet/archive/refs/tags/v1.1.1.zip) · [Release](https://github.com/Lancerman2001/teleoper_cabinet/releases/tag/v1.1.1) | Multi-camera RGB-D, date folders, single-press return home, and offline dual-RGB export |
| v1.1.0 | [Source ZIP](https://github.com/Lancerman2001/teleoper_cabinet/archive/refs/tags/v1.1.0.zip) · [Release](https://github.com/Lancerman2001/teleoper_cabinet/releases/tag/v1.1.0) | 1108 operation flow, startup positioning and camera prewarm, task-based sessions, joystick control, unlimited and optional 60-second profiles |
| v1.0.1 — Previous stable | [Source ZIP](https://github.com/Lancerman2001/teleoper_cabinet/releases/download/v1.0.1/teleoper_cabinet-1.0.1.zip) · [Release](https://github.com/Lancerman2001/teleoper_cabinet/releases/tag/v1.0.1) | Confirmed speed profiles, continuous World Z, reversed J6 mapping |
| v1.0.0 | [Original source](https://github.com/Lancerman2001/teleoper_cabinet/releases/download/v1.0.0/teleoper_cabinet-1.0.0.zip) · [Release](https://github.com/Lancerman2001/teleoper_cabinet/releases/tag/v1.0.0) | Original published baseline |

Historical tags and downloads for v1.0.1 and v1.0.0 are unchanged. For setup dependencies, see [ENVIRONMENT.md](docs/ENVIRONMENT.md); for scope and deployment checks, see [VALIDATION.md](docs/VALIDATION.md).

## v1.1.2 operation

The default full-function entry uses the unlimited profile. The optional 60-second profile shares its time budget across movement, pauses, and mode changes.

Published YAML files are portable templates. Before operating real hardware, copy the profiles, set the local controller address and workspace, verify the tool and axis directions, and configure the initial joint position and camera serials. Templates use the documentation-only address 192.0.2.1, leave the camera serial unset, and keep site confirmations disabled. Do not enable motion until the physical emergency stop and deployment settings have been checked.

## Local configuration

Create local profiles and point the one-shot profile to the local recovery profile:

~~~bash
cp toolkit/config.full-function.unlimited.yaml toolkit/config.full-function.unlimited.local.yaml
cp toolkit/config.full-function.60s.yaml toolkit/config.full-function.60s.local.yaml
cp toolkit/config.normal-restore.yaml toolkit/config.normal-restore.local.yaml
~~~

Edit the local YAML files for the deployment. In the full-function profile, set `control.one_shot_restore_config` to `config.normal-restore.local.yaml`. Under `recording.episodes.cameras`, map `cam1` to the wrist camera and `cam2` to the fixed camera with their actual serials. With both entries configured, the launcher selects both by default. Use `--cam1` or `--cam2` to select a subset. Git ignores the local profile files.

Prepare a fresh configuration without connecting to devices, then start the unlimited profile:

~~~bash
./full_test.sh --template "$PWD/toolkit/config.full-function.unlimited.local.yaml" --prepare-only
./full_test.sh --template "$PWD/toolkit/config.full-function.unlimited.local.yaml"
~~~

Use the 60-second profile when needed:

~~~bash
./full_test.sh --template "$PWD/toolkit/config.full-function.60s.local.yaml"
~~~

After the terminal confirmation, choose a task from 0 to 9. The cameras warm up for two seconds, then the controller enters standby using fresh joint feedback at the arm's current pose. The recorder discards warmup frames. Tap left Grip to return to the configured home pose at the configured speed (5% in the published templates). The optional 60-second motion budget starts on the first manual engagement.

On upgrade, set `control.initial_position.move_on_startup: false` in each existing local profile to start from the current pose. A profile with `initial_position.enabled: true` and no `move_on_startup` setting retains automatic startup positioning.

## Controller mapping

| Input | Function |
|---|---|
| Right Trigger | Align the coarse-control session; release right Grip first |
| Right Grip | Hold to allow arm motion; release to request stop |
| Right A / B | Open / close the gripper; A also follows the startup gripper prompt |
| Left Y | Switch coarse / joystick mode after stopping and returning sticks to center |
| Right stick up / down | Arm_Tip +Z / -Z in joystick mode |
| Right stick left / right | J6 rotation; confirm direction at the deployment site |
| Left stick up / down | World +Z / -Z |
| Left stick left / right | Tool Y direction |
| Left Trigger | Start a recording segment; press again to stop, save and exit |
| Left X | While idle, cycle RGB plus depth → RGB → depth → RGB plus depth |
| Left Grip | Press once to return to the configured initial position after the arm stops |

In joystick mode, each stick contributes at most one selected axis; the two sticks can be combined. Coarse-follow limits are 60 mm/s and 18 deg/s. Joystick command limits are 320 mm/s for translation and 120 deg/s for J6. Actual tracking speed depends on controller feedback. The normal Grip-release stop confirmation remains enabled.

## Recording and offline tools

The recorder stores each session under `<recording.root>/<task>/MMDD/session-*/` using the Beijing date at session start. The full-function profiles default to RGB plus depth at 640×480 and 30 Hz per configured stream. Named streams are saved separately as `rgb_cam1/`, `depth_cam1/`, `rgb_cam2/`, and `depth_cam2/` when both cameras are selected. Recording starts only when the operator presses left Trigger. State rows before recording are discarded from the episode. A session contains metadata and events; each segment contains episode metadata, states, and the selected image streams.

Align an existing episode and optionally render a review video:

~~~bash
./teleop.sh align-episode /path/to/session/episodes/episode --multiview
./make_review_video.sh /path/to/session/episodes/episode
~~~

For a completed dual-RGB door-opening recording, use the fixed-gripper exporter in a separate Python environment with LeRobot 0.7.0. It generates a 15 Hz dataset with six measured joint angles and six joint targets. The exporter supports `--date MMDD` and `--trim-start-s` for one explicitly selected recording.

~~~bash
PYTHONPATH="$PWD/toolkit" python -m teleop_toolkit.lerobot_export /path/to/open_door /path/to/new_dataset
~~~

Run the offline verification before deployment.

~~~bash
./teleop.sh verify --report /tmp/teleop-1.1.2-verification.json
~~~

Offline checks cannot validate physical stop performance, workspace safety, or headset and robot communication. See [VALIDATION.md](docs/VALIDATION.md) before deployment.
