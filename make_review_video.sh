#!/usr/bin/env bash
# Offline OpenCV export; no robot, camera or XR connection.
set -euo pipefail
teleop_video_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
exec "$teleop_video_root/run_in_env.sh" env \
    PYTHONDONTWRITEBYTECODE=1 \
    PYTHONPATH="$teleop_video_root/toolkit/.deps:$teleop_video_root/toolkit" \
    python -m teleop_toolkit.review_video "$@"
