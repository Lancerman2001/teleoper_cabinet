#!/usr/bin/env bash
# Dedicated peripheral-only profile. No automatic actuator startup on boot.
set -euo pipefail
teleop_ab_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
exec "$teleop_ab_root/teleop.sh" gripper-startup-test \
    --config "$teleop_ab_root/toolkit/config.gripper-startup-ab.yaml" "$@"
