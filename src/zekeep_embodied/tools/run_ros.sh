#!/usr/bin/env bash
set -eo pipefail
package_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
workspace_dir="$(cd -- "$package_dir/../.." && pwd)"
source "$workspace_dir/tools/environment.sh"
# ROS Humble ships its Python extensions for CPython 3.10.
runtime="${EMBODIED_PYTHON:-}"
if [[ -z "$runtime" ]]; then
    for candidate in "$ZKEEP_MINIFORGE_DIR"/envs/{embodied,act}/bin/python; do
        if [[ -x "$candidate" ]]; then
            runtime="$candidate"
            break
        fi
    done
fi

# Keep ROS message packages while avoiding Python packages from unrelated overlays.
unset PYTHONPATH
source "$workspace_dir/tools/activate_ros.sh"
runtime="${runtime:-$ZKEEP_ROS_VENV/bin/python}"
set -u
export PYTHONPATH="$package_dir/src:$workspace_dir/src/zekeep_teleop/src:${PYTHONPATH:-}"
export PYTHONNOUSERSITE=1
exec "$runtime" "$@"
