English | [简体中文](CHANGELOG-ZH.md)

# Changelog

## v1.1.0 — 2026-11-20, formal release

- Replaces the preview teleoperation tree with the functional implementation from teleop_setup_1108.
- Adds task selection, session-based recording, camera prewarm, startup positioning, and review-video generation.
- Uses 60 mm/s coarse-follow and 80 mm/s joystick translation limits; unlimited duration is the default, with an optional 60-second profile.
- Keeps the v1.1.0-preview.1 tag and the v1.0.1/v1.0.0 tags unchanged. Preview-only wrist recovery and haptics receiver code are not part of this release.
- Published templates replace local addresses, camera identifiers, workspace coordinates, and absolute data paths with safe placeholders.

## v1.1.0-preview.1 — 2026-11-08, archived preview

The preview release remains available at its original tag. It included operator stop controls, constrained wrist recovery, and haptics receiver source. Those features are not included in the formal v1.1.0 tree.

## Earlier releases

See the existing v1.0.1 and v1.0.0 tags and release notes for their original contents. Their historical source snapshots remain unchanged.
