#!/usr/bin/env bash
set -euo pipefail
root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
command=calibrate
if [[ "${1:-}" == --generate ]]; then
    command=generate
    shift
fi
mkdir -p "$root/logs"
log="$(mktemp "$root/logs/${command}_XXXXXXXX.log")"
"$root/run_python.sh" "$root/src/cli.py" "$command" "$@" 2>&1 | tee "$log"
