# Release history

English | [简体中文](CHANGELOG-ZH.md)

## v1.0.1 — 2026-11-08

- Following: translation and rotation advance independently; adaptive rotation filtering reduces fast-turn lag; input is refreshed after robot feedback while preserving control edges. Peripheral feedback queries are staggered and telemetry writes use a bounded asynchronous queue.
- Full-function template: translation 40 mm/s, orientation 12 deg/s, each joint 16 deg/s and joint step 0.32 deg at 50 Hz. Translation scale is 0.8. The existing joystick quadratic response, 2 mm / 2 deg lead, per-stick axis selection and two-stick combinations remain in this snapshot.
- Recording: a fresh left Grip hold of at least 1 s followed by release of all left controls is required to start an episode. Short pulses, startup-held buttons and stale inputs cannot start recording. Left Trigger finishes an episode; X cycles RGB, depth and RGB+depth while idle.
- Timing: preserve camera/device timestamps, robot query intervals, command SDK call intervals, and log availability/write times against the host monotonic clock. New offline `align-episode` creates a 30 Hz causal training index, bounded joint interpolation, time-quality reports and a calibration template without modifying raw files.
- Gripper: full teleoperation can perform operator-triggered preparation using the same VR connection. Ready feedback skips preparation; otherwise fresh A presses restore power and initialize/open as prompted. No arm targets are sent during preparation. The standalone gripper entry remains available.
- Packaging: explicit versions, English/Chinese change notes, links to both releases, portable templates with unconfirmed site settings, and synthetic-only test fixtures.

### Validation and remaining work

Offline tests cover the changes and failure paths with simulated devices. They do not establish physical stopping or exposure-time synchronization. See [VALIDATION.md](docs/VALIDATION.md) for the actual release check and its scope.

A previous hardware run reached the existing 2 s stop-confirmation timeout; this release retains that fault and rearm protection. It does not claim to fix the physical stopping/feedback cause. Early camera frames may still be dark during auto-exposure, and trailing frames after a fault may lack bracketing robot states; alignment rejects unusable pairs. The new recording gesture and integrated gripper path still need acceptance on real hardware.

Measured timing calibration and hand-eye calibration are not supplied. An episode without verified timing calibration is not declared ready for training. ACT/pi0 tensor/dataset export, task organization and success labels remain outside this release.

## v1.0.0 — original published baseline

Preserves commit `b49baab50572a488ace8b1ebe5b5c31cf61f3c5e`, previously published on the main branch. This tag and archive do not rewrite the original source or its internal package metadata.

Includes relative hand-pose following, coarse/fine modes, one selected axis per stick with two-stick combinations, gripper-only preparation, stop/rearm checks, one-shot launch profiles, RGB/depth/RGBD episodes, portable installation, and paired English/Chinese documentation. Its full-function template uses 30 mm/s, 9 deg/s, 12 deg/s per joint and a 0.24 deg joint step.

[Download v1.0.1](https://github.com/Lancerman2001/teleoper_cabinet/releases/tag/v1.0.1) · [Download v1.0.0](https://github.com/Lancerman2001/teleoper_cabinet/releases/tag/v1.0.0)
