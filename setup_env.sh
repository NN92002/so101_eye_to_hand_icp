#!/usr/bin/env bash
set -euo pipefail
cd -- "$(dirname -- "${BASH_SOURCE[0]}")"
if [[ "${1:-}" == --venv ]]; then
    /usr/bin/python3 -B -m venv .venv
    .venv/bin/python -B -m pip install --no-cache-dir -r requirements.txt
    export SO101_PYTHON="$PWD/.venv/bin/python"
fi
exec ./run_python.sh -c 'import sys, numpy, scipy, yaml, PIL; print(sys.executable, sys.version.split()[0]); print("NumPy", numpy.__version__, "SciPy", scipy.__version__, "PyYAML", yaml.__version__, "Pillow", PIL.__version__)'
