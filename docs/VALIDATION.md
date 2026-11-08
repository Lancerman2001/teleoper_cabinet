# Validation scope

English | [简体中文](VALIDATION-ZH.md)

The repository contains source and tests, not a deployment's recordings, runtime logs, local configurations, credentials, or device identifiers. Generated reports belong in an ignored local directory or a temporary path.

## Offline release check

Run the final staged source tree with the documented interpreter and dependencies:

```bash
python -m pip check
./teleop.sh --help
./teleop.sh verify --report /tmp/teleop-release-verification.json
./teleop.sh demo --dry-run --output /tmp/teleop-release-demo
./run_in_env.sh python -c 'import pyrealsense2'
```

The suite exercises coordinate mapping, planning and IK constraints, per-stick arbitration, coarse/fine switching, stop/rearm gates, confirmation handling, one-shot profile generation, gripper SDK boundaries, recording controls, RGB reset on observable reconnect, process/queue handling, joint deltas, estimated timestamp pairing, encoding, and failure cleanup.

Synthetic execution validates software behavior. It does not initialize actual camera/robot/VR devices, establish physical stopping distance, validate a workspace, or certify a deployment. The local test result must be checked rather than inferred from a README test count.

`demo --dry-run` requires zero actuator transmissions. `demo` without that flag can issue commands only to its simulated backend. In contrast, the `dry-run` command reads real robot/VR devices and is not an offline substitute.

Release check on 2026-11-08: **688 offline tests passed**, with zero failures or errors, using CPython 3.10 and the pinned dependency environment (including OpenCV 4.12.0.88 and RealSense 2.59.1.11053). Dependency consistency, native imports, launcher shell syntax and the publication audit passed. The 240-row dry-run demo issued zero arm, gripper and stop commands. No hardware was connected by these checks.

## v1.0.1 changes and known limits

Additional coverage exercises independent translation/rotation progress, adaptive filtering, fresh-input edge preservation, asynchronous telemetry failures, manual hold-and-release recording admission, integrated gripper preparation, timestamp provenance, bounded interpolation, calibration rejection and causal 30 Hz indices. Synthetic site confirmations exist only in test memory; shipped templates still reject unconfirmed motion.

A previous hardware run hit the 2 s stop-confirmation timeout. The release retains this protection and does not resolve the physical stopping/feedback cause. New recording-admission and integrated-gripper behavior need hardware acceptance. Early camera auto-exposure and trailing frames without bracketing states remain data-quality concerns. No measured timestamp or hand-eye calibration, ACT/pi0 exporter, task label or success annotation is bundled.

## Site acceptance before enabling motion

A deployer must verify the actual combination of hardware, firmware, native libraries, PC Service, and headset client:

1. Confirm controller address, six-axis model, current work/tool frames, joint limits, tool offset, and physical emergency-stop function.
2. Read robot feedback without actuation; check timestamps, units, active frames, and FK agreement. Restore communication before proceeding after SDK errors.
3. Inspect all PICO buttons and stick directions with the arm disconnected from command generation. Check freshness, release detection, neutral ranges, and real reconnect behavior.
4. Use integrated preparation or the separate gripper entry and confirm online, enabled, error-free feedback. The gripper-only entry must keep arm targets and arm-stop calls at zero.
5. Establish a clear operating area and suitable constraints. Validate coarse alignment, low-speed motion, fine Tool Z/Y and World Z directions, J6 sign, and mode switching.
6. Measure physical stopping and post-release movement at the intended speed. Confirm input loss and loss of tracking stop command generation. Test the physical emergency stop independently of this software.
7. Validate the selected camera mode and USB link, actual robot states, joint deltas, write throughput, interrupted-episode cleanup, and available disk space.
8. Measure temporal error and perform camera-to-robot spatial calibration for the intended dataset. Timestamp fields and factory camera extrinsics alone do not establish that calibration.

The full-function trial has unlimited total duration and no Cartesian workspace box. These options do not provide obstacle avoidance and must be reviewed for each site. Software stop confirmation is a sampled stability check, not a physical stop-distance bound or safety-rated stop.

## Recording acceptance

Check that saved mode/stream profiles match the request, depth PNG values round-trip as raw uint16 with the correct scale, frame indices and status references exist, and incomplete or unpaired data is reported explicitly. `data_complete` is a software file/pairing result, not a guarantee of zero sensor loss or useful demonstrations.

Reconnect detection is inferred from observable timestamp behavior because the SDK does not supply a true connection identifier. Very short reconnects with continuous timestamps may remain indistinguishable. State timestamps are estimated from host-side queries; physical synchronization precision must be measured separately.

## Publication check

Before a commit or push:

- Review the staged file allowlist and diff, including deleted or renamed paths.
- Include only necessary source, tests, generic templates, dependency specifications, and documentation/notices.
- Exclude local configurations, confirmed site settings, addresses/serials, credentials, environment files, SDK binaries, datasets, logs, reports, runtime profiles, consumption markers, calibration, and historical experiment records.
- Check generic templates still use placeholders and unconfirmed motion settings, and the environment launcher remains portable.
- Run the offline checks against the exact staged release, with the same files that will be published.

Run `./run_in_env.sh python scripts/check_release.py` before staging and again after staging. It enforces the source/documentation allowlist and checks common secret patterns, machine paths, and generic configuration defaults. Review the staged diff as well; pattern matching is not a complete security audit.

This project does not provide web accounts or an authenticated internet-facing control service. Do not add exposed control endpoints, plaintext credential stores, or default credentials as a deployment shortcut.
