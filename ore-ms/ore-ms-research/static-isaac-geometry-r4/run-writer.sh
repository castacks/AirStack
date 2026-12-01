#!/bin/bash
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
test "$(ls -1 /sys/class/net)" = lo
shopt -s nullglob
physical_serial=(/dev/ttyACM* /dev/ttyUSB*)
test "${#physical_serial[@]}" = 0
test ! -S /var/run/docker.sock
gpu=$(nvidia-smi --query-gpu=uuid --format=csv,noheader)
test "$gpu" = "$NVIDIA_VISIBLE_DEVICES"
printf 'GPU=%s\n' "$gpu"
printf 'R4 identity and containment preflight passed.\n'
exec /isaac-sim/python.sh /capture-input/static-isaac-geometry-r4/capture_r4.py --native-writer-probe
