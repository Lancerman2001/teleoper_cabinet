#!/usr/bin/env bash
# v1.1.0 full-function operation with a 60-second motion budget.
set -euo pipefail
teleop_entry_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
exec "$teleop_entry_root/full_test.sh" --template "$teleop_entry_root/toolkit/config.full-function.60s.yaml" "$@"
