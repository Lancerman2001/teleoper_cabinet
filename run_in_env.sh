#!/usr/bin/env bash
# Use an explicit Python environment without inheriting ROS search paths.
set -euo pipefail

teleop_repo_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"

usage() {
    cat <<'EOF'
用法: ./run_in_env.sh 命令 [参数...]

在本仓库目录中执行命令，并隔离继承的 ROS/Python 搜索路径。
环境变量：
  TELEOP_ENV_PREFIX       Python 环境目录，默认本仓库的 .venv
  TELEOP_PYTHON           可选的解释器路径，覆盖环境中的 bin/python
  TELEOP_XR_LIB           原生 XR SDK 库目录，默认本仓库的
                         third_party_src/XRoboToolkit-PC-Service-Pybind/lib
  TELEOP_EXTRA_PYTHONPATH 可选的额外 Python 搜索路径，以冒号分隔

只指定 TELEOP_PYTHON 时，环境目录由解释器所在 bin 目录的父目录推导。
额外 Python 搜索路径请使用绝对路径。
示例:
  ./run_in_env.sh python --version
  TELEOP_ENV_PREFIX=/path/to/env ./run_in_env.sh python -m pip check
  TELEOP_PYTHON=/path/to/env/bin/python ./teleop.sh --help

不传命令时只显示说明，不启动遥操作或连接设备。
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
    printf '找不到可执行的 Python。请先创建本仓库 .venv，或指定 TELEOP_ENV_PREFIX=/path/to/env 或 TELEOP_PYTHON=/path/to/python。\n' >&2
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
