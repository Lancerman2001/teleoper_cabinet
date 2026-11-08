# v1.1.0-preview.1

English | [简体中文](PREVIEW-1.1.0-ZH.md)

**Preview; physical validation is pending.** The default `main` branch and its recommended release remain **v1.0.1**. This version is isolated on `preview/1.1.0` and the fixed `v1.1.0-preview.1` tag. Existing v1.0.0 and v1.0.1 downloads are retained.

The release title contains **Preview** and GitHub's **Latest** points here. GitHub cannot give a native prerelease the Latest flag, so its API `prerelease` field is false solely to support that display. This is still a product preview. A formal v1.1.0 tag will require further testing and improvement; Latest does not mean stable.

## Added controls

The full-function templates enable `control.operator_stop_buttons`. Other profiles retain their explicitly configured behavior.

| Input | Preview behavior |
|---|---|
| Right Trigger during motion, with Grip held, or while stopping | Request controller stop and latch out further arm targets and new A/B commands; the program remains open |
| Left stick click | Request stop, confirm stopping, finalize recording and exit this teleoperation process |
| Right Grip release | Retain the ordinary segment-stop behavior |
| Right Trigger while idle and unlocked | Retain coarse coordinate alignment |
| Right stick click | Prepare a J4 retreat only in the separate wrist experiment; does not itself start motion |

The stop-button channel does not require a valid controller pose. Stop checks run before dispatching a planned target. Invalid, stale or backward button data cannot count as a fresh release. Trigger stopping takes priority over ordinary following, joystick motion and wrist recovery; an A/B edge in the same cycle is discarded. Left-click exit also applies during integrated gripper preparation. Existing gripper commands may already have reached the device; software stopping cannot reverse them.

A latched stop persists through Trigger release, held Grip and reconnection. To reset: wait for confirmed stopping, release Grip, Trigger, A/B and both stick clicks, center both sticks, then make a **new right Trigger press**. The stop gate must pass before alignment and rearm. Release Trigger before a new Grip press. Reset returns to coarse mode and discards the previous motion goal. A stopping timeout is a fault, including when exit was requested.

Both buttons depend on software, communication and controller response. Left click is a controlled program exit, not a hardware emergency stop. Neither operation opens the gripper or commands zero joint angles.

## Separate wrist experiment

Ordinary full-function templates keep `control.wrist_recovery.enabled: false`. The separate template enables the experiment but retains unconfirmed site settings. Copy and configure it locally using the same deployment checks as v1.0.1. Never mark confirmation flags solely to bypass validation.

```bash
cp toolkit/config.wrist-recovery.template.yaml toolkit/config.wrist-recovery.local.yaml

# After completing the local site configuration, validate without device IO.
./wrist_recovery_test.sh --template "$PWD/toolkit/config.wrist-recovery.local.yaml" --prepare-only

# Real-device entry: run manually only when the site is ready.
./wrist_recovery_test.sh --template "$PWD/toolkit/config.wrist-recovery.local.yaml"
```

1. Complete the existing low-speed Grip-release stopping admission in this session.
2. Deliberately check right Trigger stopping during a small motion; obtain stopping confirmation and perform the explicit reset above. This same-session check is required before retreat can be prepared.
3. Near a J4 software boundary, stop, release Grip and center both sticks. Press and release the right stick click to request a path.
4. If a path is accepted, make a new right Grip press and hold to execute. Grip release, Trigger, left click, stick movement or A/B/Y interrupts recovery.
5. Completion requests stop and leaves the stop latch set. Reset and realign before ordinary operation. No automatic repeat or return to an old target occurs.

| Constraint | Preview cap |
|---|---|
| J1–J3 | Fixed in the planned path; excessive measured drift rejects execution |
| J4 retreat | At most 3 degrees per request, toward the range interior |
| Joint speed | At most 2 degrees/s |
| Tool-origin displacement over the whole path | At most 2 mm relative to the initial Arm_Tip reference |
| Orientation change | At most 5 degrees |
| Joint tracking error | At most 1 degree |
| Execution time | At most 5 seconds |

J5 is searched for a small geometric compensation and J6 contributes the opposite rotation. Planning samples the full path with a 20% displacement/orientation margin; each live step checks feedback again. The current FK implementation is reused. There is no joint wrap, automatic homing or obstacle avoidance. If no path satisfies the constraints, the arm stays stopped.

**Arm_Tip has not been calibrated to the grasp center.** A 2 mm model bound does not establish a 2 mm bound on fingers, objects or real measured motion. This preview has not been physically tested. Recovery rows retain diagnostic states/commands and carry `control_mode=wrist_recovery`, `demonstration_valid=false`; they are not ordinary imitation-learning demonstrations.

## Haptics status

Terminal J4 margin warnings work independently of vibration. The PC sender and [Unity receiver source](../vr_client/README.md) are included. Haptics remain disabled with an empty device ID and `receiver_confirmed: false` in all published templates. No new headset APK has been compiled or installed, and vibration has not been verified.

SDK submission runs in a separate process with a bounded queue; a blocked SDK cannot perform its send on the arm-control thread. An SDK acknowledgement is recorded with `physical_vibration_confirmed: false`. Receiver compilation, device identity, API compatibility, impulse duration and actual controller response remain to be tested.

## Offline checks and rollback

Use the environment described in [ENVIRONMENT.md](ENVIRONMENT.md). These commands prohibit real robot connection, headset initialization and network connection in the runner and spawned synthetic workers. Local process IPC remains available.

```bash
./offline_check.sh
./offline_check.sh --features-only

# Optional: inspect an existing independent backup; this creates no backup.
./offline_check.sh --rollback-root /path/to/backup
```

The default runs all tests plus two 240-row synthetic demonstrations and temporary launcher preparation. Published confirmations remain false; only temporary simulated configurations receive confirmations. Reports go to the user's local state directory. The optional backup check also compares file hashes before and after. It does not validate physical hardware or an independently changed dependency environment.

The local development checkpoint passed 775 tests and its untouched rollback copy passed 723. The publication tree adds the existing release-default checks, uses synthetic kinematics fixtures and is checked separately; see [VALIDATION.md](VALIDATION.md) for its result. Runtime logs, recordings, private parameters, backups and SDK binaries are excluded from this release.

For stable operation, obtain [v1.0.1](https://github.com/Lancerman2001/teleoper_cabinet/releases/tag/v1.0.1). Keep its environment and local configuration available independently. Do not assume the new stop-button mapping exists in that version.
