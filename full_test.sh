#!/usr/bin/env bash
# Generate a fresh profile; ask OK, then select a task before device startup.
set -euo pipefail
teleop_full_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
teleop_full_logdir="$teleop_full_root/logs"
mkdir -p -- "$teleop_full_logdir"
teleop_full_log="$teleop_full_logdir/full-test-$(date +%Y%m%dT%H%M%S)-$$.log"
printf '终端日志：%s\n' "$teleop_full_log"
export PYTHONUNBUFFERED=1
"$teleop_full_root/run_in_env.sh" env \
    PYTHONPATH="$teleop_full_root/toolkit/.deps:$teleop_full_root/toolkit" \
    python -m teleop_toolkit.trial_launcher --task-menu "$@" 2>&1 | tee -i "$teleop_full_log"
