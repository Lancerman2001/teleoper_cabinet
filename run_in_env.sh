#!/usr/bin/env bash
# Use an explicit Python environment without inheriting ROS search paths.
set -euo pipefail

teleop_repo_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"

usage() {
    cat <<'EOF'
Usage: ./run_in_env.sh COMMAND [ARGS...]

Run a command from this repository with inherited ROS/Python paths removed.
Environment variables:
  TELEOP_ENV_PREFIX       Python environment directory; defaults to .venv here
  TELEOP_PYTHON           Optional interpreter overriding ENV_PREFIX/bin/python
  TELEOP_XR_LIB           Native XR SDK library directory; defaults to
                         third_party_src/XRoboToolkit-PC-Service-Pybind/lib here
  TELEOP_EXTRA_PYTHONPATH Optional colon-separated extra Python search paths

If only TELEOP_PYTHON is set, the environment prefix is inferred from its bin directory.
Use absolute paths for additional Python search locations.
Examples:
  ./run_in_env.sh python --version
  TELEOP_ENV_PREFIX=/path/to/env ./run_in_env.sh python -m pip check
  TELEOP_PYTHON=/path/to/env/bin/python ./teleop.sh --help

Without a command, show usage without starting teleoperation or connecting devices.
EOF
}

if [[ $# -eq 0 ]]; then
    usage >&2
    exit 2
fi
if [[ $1 == '--help' || $1 == '-h' ]]; then
    usage
    exit 0
fi
teleop_env_prefix="${TELEOP_ENV_PREFIX:-$teleop_repo_root/.venv}"
teleop_python_override="${TELEOP_PYTHON:-}"
teleop_python_request="${teleop_python_override:-$teleop_env_prefix/bin/python}"
if ! teleop_python_path="$(command -v -- "$teleop_python_request")" || [[ ! -x "$teleop_python_path" || -d "$teleop_python_path" ]]; then
    printf 'Python executable not found. Create .venv here or set TELEOP_ENV_PREFIX=/path/to/env or TELEOP_PYTHON=/path/to/python.\n' >&2
    exit 1
fi
teleop_python_dir="$(cd -- "$(dirname -- "$teleop_python_path")" && pwd)"
TELEOP_PYTHON="$teleop_python_dir/$(basename -- "$teleop_python_path")"
if [[ -n "$teleop_python_override" && -z "${TELEOP_ENV_PREFIX:-}" ]]; then
    teleop_env_prefix="$(dirname -- "$teleop_python_dir")"
fi
if [[ "$teleop_env_prefix" != /* ]]; then
    teleop_env_prefix="$PWD/$teleop_env_prefix"
fi
TELEOP_ENV_PREFIX="$teleop_env_prefix"
TELEOP_XR_LIB="${TELEOP_XR_LIB:-$teleop_repo_root/third_party_src/XRoboToolkit-PC-Service-Pybind/lib}"
if [[ "$TELEOP_XR_LIB" != /* ]]; then
    TELEOP_XR_LIB="$PWD/$TELEOP_XR_LIB"
fi

# Remove those inherited search paths only for this process and its children.
while IFS= read -r teleop_env_name; do
    case "$teleop_env_name" in
        ROS_*|AMENT_*|COLCON_*|CMAKE_*|CONDA_*|RMW_*|RCUTILS_*|_CE_CONDA|_CE_M)
            unset "$teleop_env_name"
            ;;
    esac
done < <(compgen -e)
unset PYTHONPATH PYTHONHOME PYTHONUSERBASE VIRTUAL_ENV PKG_CONFIG_PATH

export PYTHONNOUSERSITE=1
export TELEOP_ENV_PREFIX TELEOP_PYTHON TELEOP_XR_LIB
export PATH="$teleop_python_dir:$TELEOP_ENV_PREFIX/bin:/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin"
export LD_LIBRARY_PATH="$TELEOP_XR_LIB:$TELEOP_ENV_PREFIX/lib"
if [[ -n "${TELEOP_EXTRA_PYTHONPATH:-}" ]]; then
    export PYTHONPATH="$TELEOP_EXTRA_PYTHONPATH"
fi

cd "$teleop_repo_root"
if [[ "$1" == python || "$1" == python3 ]]; then
    shift
    set -- "$TELEOP_PYTHON" "$@"
fi
exec "$@"
