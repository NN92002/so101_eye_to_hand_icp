#!/usr/bin/env bash
set -euo pipefail
root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
if [[ "${1:-}" == --export-only ]]; then
    mkdir -p "$root/.local"
    exec "$root/run_python.sh" "$root/src/export_scene.py" "$root/.local/so101.usda"
fi
isaac_root="$(cd -- "${ISAAC_PATH:-/home/neaf6000pro/isaacsim}" && pwd)"
if [[ ! -x "$isaac_root/python.sh" ]]; then
    echo "Isaac Sim python.sh is unavailable under $isaac_root" >&2
    exit 1
fi
mkdir -p "$root/.local/kit" "$root/logs"
"$root/run_python.sh" "$root/src/export_scene.py" "$root/.local/so101.usda"
log="$(mktemp "$root/logs/simulation_XXXXXXXX.log")"
if [[ -z "${VK_ICD_FILENAMES:-}" && -r /usr/share/vulkan/icd.d/nvidia_icd.json ]]; then
    export VK_ICD_FILENAMES=/usr/share/vulkan/icd.d/nvidia_icd.json
fi
cd -- "$root"
env -u PYTHONPATH -u PYTHONHOME -u PYTHONEXE -u LD_LIBRARY_PATH -u LD_PRELOAD \
    -u CONDA_PREFIX -u CONDA_DEFAULT_ENV -u CONDA_SHLVL \
    PYTHONDONTWRITEBYTECODE=1 PYTHONNOUSERSITE=1 XDG_CACHE_HOME="$root/.local/cache" \
    "$isaac_root/python.sh" --no-ros-env "$root/src/simulation.py" \
    --scene "$root/.local/so101.usda" --portable-root "$root/.local/kit" "$@" 2>&1 | tee "$log"
