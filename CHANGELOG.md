# Release history

English | [简体中文](CHANGELOG-ZH.md)

## v1.1.0-preview.1 — 2026-11-08, Preview · Latest

- Default main functional code and the recommended stable release remain v1.0.1. Original v1.0.0/v1.0.1 tags, releases and downloads are retained. Preview code is isolated on preview/1.1.0 and v1.1.0-preview.1.
- Full profiles add right Trigger stop/latch with explicit release and reset, plus left-stick-click stop, confirmation, save and exit. Stop reads do not require valid pose; checks repeat before command dispatch.
- Separate wrist experiment fixes J1–J3 and retreats J4 at most 3 degrees at 2 degrees/s. The 2 mm whole-path Arm_Tip model bound is not a measured grasp-center guarantee. Ordinary entries keep recovery disabled.
- J4 terminal margin warnings, isolated-process haptic submission and Unity receiver source. Haptics are off by default; no APK or physical vibration has been validated.
- The publication tree passes 782 offline tests, including 52 added feature tests, two 240-row synthetic demonstrations and temporary launcher checks. No real hardware was connected or driven; physical stopping, tool movement and headset integration remain pending.
- GitHub's native prerelease flag is off to allow a Preview title plus Latest. Product status remains Preview. Formal v1.1.0 will be published separately after further testing and improvement.

[Preview release notes](https://github.com/Lancerman2001/teleoper_cabinet/releases/tag/v1.1.0-preview.1)

## v1.0.1 — 2026-11-08, official

- Two duration entries: `teleop_unlimited.sh` removes the total motion-duration budget; `teleop_60s.sh` retains a 60 s budget shared across pauses and mode switches. `full_test.sh` defaults to the unlimited template. Both entries keep operator confirmation and the same startup/stop checks.
- Accepted command profiles: coarse following 60 mm/s, orientation 18 deg/s, each joint 24 deg/s and 0.48 deg per 50 Hz step; joystick translation 80 mm/s, J6/orientation 30 deg/s, each joint 32 deg/s and 0.64 deg per step. Translation gain is 0.7; actual motion remains constrained by feedback, IK and joint limits.
- Startup admission: before the configured rates or joystick mode are available, perform a small 20 mm/s, 6 deg/s following motion within a 10 mm / 1 deg requested range, then release Grip. The matching stop must confirm within 1 s with at most 1 deg of joint-feedback drift; a fresh post-stop Grip release is still required. Failure ends the run.
- Continuous World Z: near the planning lead bound, wait on the last validated joint target and resume as feedback catches up. Planning leaves 20% margin inside the unchanged 5 mm / 3 deg hard bound. Continuous waiting for 1 s, an exceeded hard bound and other failures still stop/hold. The lead bound is not a total travel limit.
- Joystick mapping: each stick selects one axis and both sticks may combine. Right-stick horizontal sign is reversed (`right_x: -1`): left requests negative J6, right positive J6. World Z, Tool Z/Y and the other signs are unchanged. Input uses a 0.15 deadzone and linear response.
- Following response: independent translation/rotation progress, adaptive rotation filtering, fresh input after feedback with preserved button edges, staggered peripheral queries and asynchronous telemetry.
- Recording: deliberate left Grip hold of at least 1 s followed by release starts a formal episode; Trigger finishes it and X selects RGB/depth/RGBD while idle. Gripper preparation remains integrated and operator-triggered.
- Timing: host monotonic timestamp provenance, SDK call intervals and offline `align-episode` with causal 30 Hz indices, bounded joint interpolation, calibration templates and time-quality reports.
- Packaging: paired English/Chinese documentation, portable unconfirmed site templates, source ZIP/checksums and retained v1.0.0 links. The previously published v1.0.1 snapshot is preserved as [v1.0.1-preview.1](https://github.com/Lancerman2001/teleoper_cabinet/releases/tag/v1.0.1-preview.1).

### Validation and limits

All **730 offline tests pass** in the pinned dependency environment. Unlimited operation is tested with fresh simulated motion after 60 s and with failed startup-stop admission. Timed field runs exercised the newer controls and feedback-wait behavior; the unlimited entry has not been independently validated for prolonged hardware operation. Startup checks are software diagnostics, not certified stopping performance.

A prior physical stopping/feedback timeout remains a deployment concern. A recorded startup check was also correctly rejected for exceeding the stricter admission deadline. Keep physical stopping validation, input loss handling and the emergency stop separate from offline test results. Camera auto-exposure, trailing unpaired frames, measured timing/hand-eye calibration, task labels and ACT/pi0 export remain outside this release's completed validation.

## v1.0.0 — original published baseline

Preserves commit `b49baab50572a488ace8b1ebe5b5c31cf61f3c5e`, previously published on the main branch. This tag and archive do not rewrite the original source or its internal package metadata.

Includes relative hand-pose following, coarse/fine modes, one selected axis per stick with two-stick combinations, gripper-only preparation, stop/rearm checks, one-shot launch profiles, RGB/depth/RGBD episodes, portable installation, and paired English/Chinese documentation. Its full-function template uses 30 mm/s, 9 deg/s, 12 deg/s per joint and a 0.24 deg joint step.

[Download v1.0.1](https://github.com/Lancerman2001/teleoper_cabinet/releases/tag/v1.0.1) · [Download v1.0.0](https://github.com/Lancerman2001/teleoper_cabinet/releases/tag/v1.0.0)
