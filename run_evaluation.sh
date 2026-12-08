#!/usr/bin/env bash
set -euo pipefail
root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
mkdir -p "$root/logs"
log="$(mktemp "$root/logs/evaluation_XXXXXXXX.log")"
"$root/run_python.sh" "$root/src/cli.py" evaluate "$@" 2>&1 | tee "$log"
