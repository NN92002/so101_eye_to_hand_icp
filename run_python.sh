#!/usr/bin/env bash
set -euo pipefail
root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
python_bin="${SO101_PYTHON:-/usr/bin/python3}"
if [[ -z "${SO101_PYTHON:-}" && -x "$root/.venv/bin/python" ]]; then
    python_bin="$root/.venv/bin/python"
fi
exec env -u PYTHONPATH -u PYTHONHOME -u LD_LIBRARY_PATH -u LD_PRELOAD "$python_bin" -EsB "$@"
