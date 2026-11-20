# Teleoperation toolkit

See the repository [README](../README.md) for the v1.1.0 operation guide.

- teleop_toolkit/: arm control, gripper, recording, task selection, and time alignment.
- config.full-function.template.yaml: default full-function settings.
- config.full-function.unlimited.yaml and config.full-function.60s.yaml: unlimited and optional timed profiles.
- config.normal-restore.yaml: low-speed recovery profile.
- config.recording-d435.yaml and config.gripper-startup-ab.yaml: read-only recording and gripper preparation.
- tests/: offline regression tests and synthetic fixtures.
- runs/: generated one-shot profiles; ignored by Git.

Local deployment values belong in ignored .local.yaml copies. The repository does not include field recordings, runtime logs, consumed one-shot profiles, SDK binaries, or local device identifiers.
