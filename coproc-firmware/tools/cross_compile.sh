#!/usr/bin/env bash
# Cross-compile the co-processor sketch for the real board, without the board.
#
# Runs exactly the compile of coproc-firmware/README.md, "On the board: building and flashing",
# step 4, for the Arduino Nano 33 BLE Sense Rev2 (FQBN arduino:mbed_nano:nano33ble), and prints the
# flash and RAM use the build reports. Optional thresholds turn that use into a failure.
#
# Usage:  coproc-firmware/tools/cross_compile.sh [options]     (from any directory)
#
# Requires arduino-cli on PATH (or $ARDUINO_CLI) and, unless --install is given, the core already
# installed (README step 2).

set -euo pipefail

# The core version this firmware was last checked against (README, step 2). --install pins it.
CORE_VERSION=4.6.0
CORE=arduino:mbed_nano
FQBN=arduino:mbed_nano:nano33ble

usage() {
    cat <<EOF
Usage: $(basename "$0") [options]

Cross-compile coproc-firmware/arduino/coproc for $FQBN and report flash/RAM use.

Options:
  --install            first run 'core update-index' and 'core install $CORE@$CORE_VERSION'
  --build-path DIR     keep the build here, so rebuilds are incremental
                       (default: \${TMPDIR:-/tmp}/coproc-firmware-build)
  --max-flash-pct N    fail if the sketch uses more than N% of flash (default 80)
  --max-ram-pct N      fail if global variables use more than N% of RAM (default 80)
  --define NAME=VALUE  pass -DNAME=VALUE to the sketch's compile; repeatable. The sketch's
                       build-time switches (COPROC_RX_VARIANT, COPROC_TX_QUEUE, COPROC_USBD_FIX)
                       are listed at the top of arduino/coproc/coproc.ino. COPROC_USBD_FIX=1
                       also adds the linker flag it needs:
                       -Wl,--wrap=nrf_drv_usbd_epout_size_get
  -h, --help           show this help

Environment:
  ARDUINO_CLI          the arduino-cli binary to use (default: arduino-cli on PATH)
  HTTPS_PROXY          copied to ARDUINO_NETWORK_PROXY when that is unset (see the README's
                       "Behind an HTTPS proxy"); arduino-cli's other ARDUINO_* variables pass through
EOF
}

die() {
    echo "cross_compile.sh: $*" >&2
    exit 1
}

is_pct() {
    [[ "$1" =~ ^[0-9]+$ ]] && ((10#$1 <= 100))
}

install=0
build_path="${TMPDIR:-/tmp}/coproc-firmware-build"
max_flash_pct=80
max_ram_pct=80
defines=()
link_flags=()

while (($# > 0)); do
    case "$1" in
    --install) install=1 ;;
    --build-path)
        (($# >= 2)) || die "--build-path needs a directory"
        build_path="$2"
        shift
        ;;
    --max-flash-pct)
        is_pct "${2:-}" || die "--max-flash-pct needs a whole number from 0 to 100"
        max_flash_pct=$((10#$2))
        shift
        ;;
    --max-ram-pct)
        is_pct "${2:-}" || die "--max-ram-pct needs a whole number from 0 to 100"
        max_ram_pct=$((10#$2))
        shift
        ;;
    --define)
        [[ "${2:-}" =~ ^[A-Za-z_][A-Za-z0-9_]*(=[^[:space:]]*)?$ ]] ||
            die "--define needs NAME or NAME=VALUE (no spaces)"
        defines+=("-D$2")
        if [[ "$2" =~ ^COPROC_USBD_FIX=([0-9]+)$ ]] && ((BASH_REMATCH[1] != 0)); then
            link_flags+=("-Wl,--wrap=nrf_drv_usbd_epout_size_get")
        fi
        shift
        ;;
    -h | --help)
        usage
        exit 0
        ;;
    *)
        usage >&2
        die "unknown option: $1"
        ;;
    esac
    shift
done

script_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
repo_root="$(cd "$script_dir/../.." && pwd)"

cli="${ARDUINO_CLI:-arduino-cli}"
if ! command -v "$cli" >/dev/null 2>&1; then
    cat >&2 <<EOF
cross_compile.sh: '$cli' not found.
Install arduino-cli and the board's core as coproc-firmware/README.md describes
("On the board: building and flashing", step 2: Install the toolchain), or run this
script with --install once arduino-cli is on PATH. Set ARDUINO_CLI to use a binary
that is not on PATH.
EOF
    exit 127
fi

# arduino-cli ignores HTTPS_PROXY and reads only its own ARDUINO_NETWORK_PROXY (or network.proxy in
# its config). Only --install touches the network, but setting it costs nothing.
if [[ -z "${ARDUINO_NETWORK_PROXY:-}" && -n "${HTTPS_PROXY:-}" ]]; then
    export ARDUINO_NETWORK_PROXY="$HTTPS_PROXY"
fi

if ((install)); then
    "$cli" core update-index
    "$cli" core install "$CORE@$CORE_VERSION"
fi

mkdir -p "$build_path"
log="$(mktemp "${TMPDIR:-/tmp}/coproc-compile.XXXXXX")"
trap 'rm -f "$log"' EXIT

# The command of README step 4, plus a build path and the default warning level, and --define's
# flags as build properties (compiler.cpp.extra_flags reaches every C++ compile, the
# compiler.c.elf.extra_flags only the link).
props=()
if ((${#defines[@]} > 0)); then
    props+=(--build-property "compiler.cpp.extra_flags=${defines[*]}")
fi
if ((${#link_flags[@]} > 0)); then
    props+=(--build-property "compiler.c.elf.extra_flags=${link_flags[*]}")
fi
cd "$repo_root"
started=$SECONDS
if ! "$cli" compile --no-color --fqbn "$FQBN" \
    --library coproc-firmware/core --library coproc-firmware/third_party/ArduinoJson \
    --build-path "$build_path" --warnings default "${props[@]}" \
    coproc-firmware/arduino/coproc 2>&1 | tee "$log"; then
    die "compile failed"
fi
elapsed=$((SECONDS - started))

# arduino-cli 1.3.1 prints, on success:
#   Sketch uses 101776 bytes (10%) of program storage space. Maximum is 983040 bytes.
#   Global variables use 56488 bytes (21%) of dynamic memory, leaving ... Maximum is 262144 bytes.
flash_line="$(grep -E '^Sketch uses [0-9]+ bytes' "$log" | tail -n 1 || true)"
ram_line="$(grep -E '^Global variables use [0-9]+ bytes' "$log" | tail -n 1 || true)"
[[ -n "$flash_line" && -n "$ram_line" ]] ||
    die "compile succeeded but its flash/RAM lines were not found (arduino-cli output changed?)"

used() { sed -E 's/^[^0-9]* ([0-9]+) bytes.*/\1/' <<<"$1"; }
maximum() { sed -E 's/.*Maximum is ([0-9]+) bytes.*/\1/' <<<"$1"; }
flash_used=$(used "$flash_line")
flash_max=$(maximum "$flash_line")
ram_used=$(used "$ram_line")
ram_max=$(maximum "$ram_line")

echo
echo "== $FQBN, built in ${elapsed}s at $build_path${defines[*]:+ with ${defines[*]}}"
echo "$flash_line"
echo "$ram_line"

# Compare bytes against the limit rather than the rounded percentage arduino-cli prints.
failed=0
if ((flash_used * 100 > flash_max * max_flash_pct)); then
    echo "FAIL: flash $flash_used of $flash_max bytes is over the ${max_flash_pct}% limit" >&2
    failed=1
fi
if ((ram_used * 100 > ram_max * max_ram_pct)); then
    echo "FAIL: RAM $ram_used of $ram_max bytes is over the ${max_ram_pct}% limit" >&2
    failed=1
fi
((failed == 0)) || exit 1
echo "OK: within ${max_flash_pct}% flash and ${max_ram_pct}% RAM"
