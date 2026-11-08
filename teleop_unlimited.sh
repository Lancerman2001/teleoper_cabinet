#!/usr/bin/env bash
# v1.0.1 full-function operation without a total motion-duration limit.
set -euo pipefail
teleop_entry_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
exec "$teleop_entry_root/full_test.sh" --template "$teleop_entry_root/toolkit/config.full-function.unlimited.yaml" "$@"
