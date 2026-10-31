#!/usr/bin/env bash
set -euo pipefail
teleop_record_setup="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
exec "$teleop_record_setup/teleop.sh" record-episodes \
    --config "$teleop_record_setup/toolkit/config.recording-d435.yaml" "$@"
