#!/bin/bash
# Inside the isolated, pinned worker container. Only the scratch output is writable.
set -euo pipefail
cd /isaac-sim
test "$(id -u):$(id -g)" = 1234:1234
test "$(ls /sys/class/net)" = lo
test "$(awk '/^CapEff:/ {print $2}' /proc/self/status)" = 0000000000000000
test "$(awk '/^NoNewPrivs:/ {print $2}' /proc/self/status)" = 1
test "$(nvidia-smi --query-gpu=uuid --format=csv,noheader)" = "$NVIDIA_VISIBLE_DEVICES"
cat /isaac-sim/VERSION > /capture-output/isaac-version.txt
export PYTHONPATH="/capture-input/r4:/capture-input/annotator:/capture-input/recorder:$PYTHONPATH"
/usr/bin/time -v -o /capture-output/cadence-time.txt timeout -k 15s 240s ./python.sh -c 'from pathlib import Path; from explicit_clock_r4 import main; main(Path("/capture-output/cadence"), Path("/capture-input/stage.usda"), cadence=True)' --portable --portable-root /tmp/t110-cadence > /capture-output/cadence.log 2>&1 || echo "$?" > /capture-output/cadence-exit.txt
/usr/bin/time -v -o /capture-output/replay-time.txt timeout -k 15s 480s ./python.sh /capture-input/record.py /capture-input/stage.usda /capture-output/replay --portable --portable-root /tmp/t110-replay > /capture-output/replay.log 2>&1 || echo "$?" > /capture-output/replay-exit.txt
