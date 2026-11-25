English | [简体中文](CHANGELOG-ZH.md)

# Changelog

## v1.1.1 — 2026-11-25

- Add serial-based camera selection and multi-view alignment. Configured cameras default to 30 Hz RGB and depth with separate image directories.
- Save task sessions in Beijing-date MMDD folders and allow date selection in the offline dual-RGB LeRobot exporter.
- Add single-press return to the configured initial pose and normalize mode-2 gripper feedback to opening 1 while retaining raw feedback.
- Set joystick command limits to 320 mm/s and 120 deg/s for J6. Preserve the normal Grip-release stop confirmation.

## v1.1.0 — 2026-11-20, formal release

- Replaces the preview teleoperation tree with the functional implementation from teleop_setup_1108.
- Adds task selection, session-based recording, camera prewarm, startup positioning, and review-video generation.
- Uses 60 mm/s coarse-follow and 80 mm/s joystick translation limits; unlimited duration is the default, with an optional 60-second profile.
- Published templates replace local addresses, camera identifiers, workspace coordinates, and absolute data paths with safe placeholders.

## Earlier releases

See the existing v1.0.1 and v1.0.0 tags and release notes for their original contents. Their historical source snapshots remain unchanged.
