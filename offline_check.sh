#!/usr/bin/env bash
# Offline verification only. The Python runner forbids real robot/XR sessions.
set -euo pipefail
teleop_check_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
exec "$teleop_check_root/run_in_env.sh" env PYTHONDONTWRITEBYTECODE=1 \
    OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 \
    python "$teleop_check_root/tools/offline_check.py" "$@"
