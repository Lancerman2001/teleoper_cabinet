#!/usr/bin/env bash
# Separate small-step wrist experiment; main teleoperation does not enable it.
set -euo pipefail
teleop_wrist_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
exec "$teleop_wrist_root/full_test.sh" --template "$teleop_wrist_root/toolkit/config.wrist-recovery.template.yaml" "$@"
