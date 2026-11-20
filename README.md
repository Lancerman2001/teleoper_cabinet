# PICO4U Teleoperation and RealSense Recording

English | [简体中文](README-ZH.md)


**Repository homepage:** the default main branch retains the v1.0.1 code. To use the v1.1.0 instructions below, download its release or run `git checkout v1.1.0` in your clone first.
**v1.1.0 is the formal release based on the 1108 teleoperation setup.** It provides relative Cartesian control for a six-axis RealMan arm, joystick fine control, gripper operation, and segmented recording from one RealSense D435/D435i. The repository is private; downloads require repository access.

## Versions and downloads

| Version | Download | Summary |
|---|---|---|
| **v1.1.0 — Recommended stable · Latest** | [Source ZIP](https://github.com/Lancerman2001/teleoper_cabinet/archive/refs/tags/v1.1.0.zip) · [Release](https://github.com/Lancerman2001/teleoper_cabinet/releases/tag/v1.1.0) | 1108 operation flow, startup positioning and camera prewarm, task-based sessions, joystick control, unlimited and optional 60-second profiles |
| v1.1.0-preview.1 — Archived preview | [Original preview source](https://github.com/Lancerman2001/teleoper_cabinet/archive/refs/tags/v1.1.0-preview.1.zip) | Historical preview snapshot; its tag is retained |
| v1.0.1 — Previous stable | [Source ZIP](https://github.com/Lancerman2001/teleoper_cabinet/releases/download/v1.0.1/teleoper_cabinet-1.0.1.zip) · [Release](https://github.com/Lancerman2001/teleoper_cabinet/releases/tag/v1.0.1) | Confirmed speed profiles, continuous World Z, reversed J6 mapping |
| v1.0.0 | [Original source](https://github.com/Lancerman2001/teleoper_cabinet/releases/download/v1.0.0/teleoper_cabinet-1.0.0.zip) · [Release](https://github.com/Lancerman2001/teleoper_cabinet/releases/tag/v1.0.0) | Original published baseline |

Historical tags and downloads for v1.0.1 and v1.0.0 are unchanged. For setup dependencies, see [ENVIRONMENT.md](https://github.com/Lancerman2001/teleoper_cabinet/blob/v1.1.0/docs/ENVIRONMENT.md); for scope and deployment checks, see [VALIDATION.md](https://github.com/Lancerman2001/teleoper_cabinet/blob/v1.1.0/docs/VALIDATION.md).

## v1.1.0 operation

The default full-function entry uses the unlimited profile. The optional 60-second profile shares its time budget across movement, pauses, and mode changes.

Published YAML files are portable templates. Before operating real hardware, copy the profiles, set the local controller address and workspace, verify the tool and axis directions, and set camera details as needed. Templates use the documentation-only address 192.0.2.1, leave the camera serial unset, and keep site confirmations disabled. Do not enable motion until the physical emergency stop and deployment settings have been checked.

## Local configuration

Create local profiles and point the one-shot profile to the local recovery profile:

~~~bash
cp toolkit/config.full-function.unlimited.yaml toolkit/config.full-function.unlimited.local.yaml
cp toolkit/config.full-function.60s.yaml toolkit/config.full-function.60s.local.yaml
cp toolkit/config.normal-restore.yaml toolkit/config.normal-restore.local.yaml
~~~

Edit the local YAML files for the deployment. In the full-function profile, set control.one_shot_restore_config to config.normal-restore.local.yaml. Keep local files private; *.local.yaml files are ignored by Git.

Prepare a fresh configuration without connecting to devices, then start the unlimited profile:

~~~bash
./full_test.sh --template "$PWD/toolkit/config.full-function.unlimited.local.yaml" --prepare-only
./full_test.sh --template "$PWD/toolkit/config.full-function.unlimited.local.yaml"
~~~

Use the 60-second profile when needed:

~~~bash
./full_test.sh --template "$PWD/toolkit/config.full-function.60s.local.yaml"
~~~

After the terminal confirmation, choose a task from 0 to 9. The arm moves once to the configured initial joint position at 5% speed; startup waits for position and stability feedback. The camera warms up for two seconds, and warmup frames are discarded. These steps happen before teleoperation and do not consume the optional 60-second motion budget.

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
| Left X | While idle, cycle RGB, depth, and RGB plus depth |
| Left Grip | Does not start recording |

In joystick mode, each stick contributes at most one selected axis; the two sticks can be combined. Coarse-follow limits are 60 mm/s and 18 deg/s. Joystick limits are 80 mm/s and 30 deg/s for J6. These are software command limits, not certified physical stopping limits. The normal Grip-release stop confirmation remains enabled.

## Recording and offline tools

A session is assigned to the selected task directory. Recording starts only when the operator presses left Trigger. State rows before recording are discarded from the episode. A session contains metadata and events; each segment contains episode metadata, states, and the selected image streams.

Align an existing episode and optionally render a review video:

~~~bash
./teleop.sh align-episode /path/to/session/episodes/episode
./make_review_video.sh /path/to/session/episodes/episode
~~~

Offline checks do not drive the arm:

~~~bash
./teleop.sh verify --report /tmp/teleop-1.1.0-verification.json
~~~

Offline checks cannot validate physical stop performance, workspace safety, or headset and robot communication. See [VALIDATION.md](https://github.com/Lancerman2001/teleoper_cabinet/blob/v1.1.0/docs/VALIDATION.md) before deployment.
