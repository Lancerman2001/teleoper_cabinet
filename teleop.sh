#!/usr/bin/env bash
set -euo pipefail
teleop_setup_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
teleop_toolkit_root="$teleop_setup_root/toolkit"
teleop_calling_dir="$PWD"
exec "$teleop_setup_root/run_in_env.sh" env \
    PYTHONPATH="$teleop_toolkit_root/.deps:$teleop_toolkit_root" \
    bash --noprofile --norc -c 'cd -- "$1"; shift; exec python -m teleop_toolkit "$@"' \
    teleop-toolkit "$teleop_calling_dir" "$@"
