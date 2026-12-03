#!/usr/bin/env bash
# Run the conformance checker against one of the host simulators, the way CI does, and clean up.
#
# Usage:  coproc-firmware/tools/ci_check_pty.sh PTY_BINARY [PTY_OPTIONS...]
#   e.g.  ci_check_pty.sh build/coproc-firmware/coproc_pty --bmi270 --twim
#
# Starts PTY_BINARY in the background, reads the pty path it prints on its first line (giving up
# after 10 s), runs `coproc_tool.py check --port <that path>`, and always stops the simulator,
# whatever the check did. Exits with the checker's status. README, "Without the board".

set -euo pipefail

(($# >= 1)) || {
    echo "usage: $(basename "$0") PTY_BINARY [PTY_OPTIONS...]" >&2
    exit 2
}

script_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
pty_bin="$1"
shift

work="$(mktemp -d "${TMPDIR:-/tmp}/coproc-ci-pty.XXXXXX")"
pid=""
cleanup() {
    if [[ -n "$pid" ]]; then
        kill "$pid" 2>/dev/null || true
        wait "$pid" 2>/dev/null || true
    fi
    rm -rf "$work"
}
trap cleanup EXIT

"$pty_bin" "$@" >"$work/out" 2>"$work/err" &
pid=$!

port=""
for _ in $(seq 1 100); do
    if [[ -s "$work/out" ]]; then
        port="$(head -n 1 "$work/out")"
        # The line is complete once it ends in a newline; an empty or partial read tries again.
        [[ -n "$port" && -e "$port" ]] && break
        port=""
    fi
    kill -0 "$pid" 2>/dev/null || break
    sleep 0.1
done

if [[ -z "$port" ]]; then
    echo "ci_check_pty.sh: $pty_bin did not print a pty path within 10 s" >&2
    cat "$work/err" >&2 || true
    exit 1
fi

echo "== $(basename "$pty_bin") $* on $port"
status=0
python3 "$script_dir/coproc_tool.py" check --port "$port" || status=$?
if ((status != 0)); then
    echo "-- simulator stderr (tail)" >&2
    tail -n 20 "$work/err" >&2 || true
fi
exit "$status"
