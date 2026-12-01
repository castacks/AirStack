#!/bin/bash
check_interfaces() {
    local expected=lo actual
    if ! actual=$(ls -1 -- "$1"); then
        printf 'R4 interface inventory failed: expected=%q path=%q\n' "$expected" "$1" >&2
        return 1
    fi
    printf 'R4 interface inventory: expected=%q observed=%q\n' "$expected" "$actual"
    if [[ "$actual" != "$expected" ]]; then
        printf 'R4 isolation predicate failed: observed interface listing must equal lo\n' >&2
        return 1
    fi
}

# Allow the interface gate to be exercised with offline directories.
if [[ "${BASH_SOURCE[0]}" != "$0" ]]; then
    return
fi
set -euo pipefail
trap 'printf "R4 bootstrap failed at line %s: %s\n" "$LINENO" "$BASH_COMMAND" >&2' ERR

# Gate Isaac startup inside the same container, before any native acquisition.
test "$(id -u):$(id -g):$(id -G)" = "1234:1234:1234"
id
grep -E '^(CapEff|NoNewPrivs):' /proc/self/status
test "$(awk '/^CapEff:/ {print $2}' /proc/self/status)" = 0000000000000000
test "$(awk '/^NoNewPrivs:/ {print $2}' /proc/self/status)" = 1
test -x /isaac-sim/python.sh
test -r /capture-input/stage.usda
test ! -w /capture-input/stage.usda
test -w /capture-output
test -w "$HOME"
test -w "$TMPDIR"
printf 'R4 runtime: hostname=%q network_namespace=%q gpu_request=%q ros_domain=%q kernel=%q\n' \
    "$(hostname)" "$(readlink /proc/self/ns/net)" "${NVIDIA_VISIBLE_DEVICES:-}" "${ROS_DOMAIN_ID:-}" "$(uname -r)"
check_interfaces /sys/class/net
shopt -s nullglob
physical_serial=(/dev/ttyACM* /dev/ttyUSB*)
test "${#physical_serial[@]}" = 0
test ! -S /var/run/docker.sock
gpu=$(nvidia-smi --query-gpu=uuid --format=csv,noheader)
test "$gpu" = "$NVIDIA_VISIBLE_DEVICES"
printf 'GPU=%s\n' "$gpu"
printf 'R4 identity and containment preflight passed.\n'
exec /isaac-sim/python.sh /capture-input/static-isaac-geometry-r4/capture_r4.py --native-writer-probe
