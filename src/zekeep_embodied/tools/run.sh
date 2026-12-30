#!/usr/bin/env bash
set -euo pipefail
package_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
workspace_dir="$(cd -- "$package_dir/../.." && pwd)"
source "$workspace_dir/tools/environment.sh"
forge="${ZKEEP_MINIFORGE_DIR:-$HOME/miniforge3}"

# Pick explicit override, or first environment that actually has HDF5 + serial deps installed.
runtime="${EMBODIED_PYTHON:-}"
if [[ -z "$runtime" ]]; then
    for candidate in \
        "$workspace_dir/third_party/openpi/.venv/bin/python" \
        "$forge/envs/embodied/bin/python" \
        "$forge/envs/act/bin/python"; do
        if [[ -x "$candidate" ]] && env -u PYTHONHOME PYTHONNOUSERSITE=1 "$candidate" -c 'import h5py, omegaconf, serial' 2>/dev/null; then
            runtime="$candidate"
            break
        fi
    done
fi
[[ -n "$runtime" && -x "$runtime" ]] || {
    printf '未找到可用的数采 Python 环境；请运行 bash tools/install_optional.sh openpi（或 models / collect）\n' >&2
    exit 1
}
exec env -u PYTHONHOME -u LD_LIBRARY_PATH PYTHONPATH="$package_dir/src" PYTHONNOUSERSITE=1 "$runtime" "$@"
