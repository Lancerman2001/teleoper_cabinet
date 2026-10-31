#!/usr/bin/env bash
set -euo pipefail
teleop_setup_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
teleop_toolkit_root="$teleop_setup_root/toolkit"
teleop_calling_dir="$PWD"
teleop_pythonpath="${TELEOP_EXTRA_PYTHONPATH:+$TELEOP_EXTRA_PYTHONPATH:}$teleop_toolkit_root"
exec "$teleop_setup_root/run_in_env.sh" env \
    PYTHONPATH="$teleop_pythonpath" \
    bash --noprofile --norc -c 'cd -- "$1"; shift; exec "$TELEOP_PYTHON" -m teleop_toolkit "$@"' \
    teleop-toolkit "$teleop_calling_dir" "$@"
