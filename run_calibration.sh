#!/usr/bin/env bash
set -euo pipefail
root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
case "${1:-}" in
    --charuco) entry=charuco ;;
    --hand-eye) entry=hand_eye ;;
esac
if [[ -n "${entry:-}" ]]; then
    shift
    mkdir -p "$root/logs"
    log="$(mktemp "$root/logs/${entry}_XXXXXXXX.log")"
    "$root/run_python.sh" "$root/src/${entry}.py" "$@" 2>&1 | tee "$log"
    exit
fi
command=calibrate
if [[ "${1:-}" == --generate ]]; then
    command=generate
    shift
fi
mkdir -p "$root/logs"
log="$(mktemp "$root/logs/${command}_XXXXXXXX.log")"
"$root/run_python.sh" "$root/src/cli.py" "$command" "$@" 2>&1 | tee "$log"
