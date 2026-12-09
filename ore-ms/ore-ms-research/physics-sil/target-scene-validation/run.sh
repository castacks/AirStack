#!/usr/bin/env bash
# Run T58 in the existing AirStack Isaac container. Leave operational services running.
set -euo pipefail

kit_container=isaac-sim-livestream
repo=$(git -C "$(dirname "$0")" rev-parse --show-toplevel)
study=/isaac-sim/AirStack/ore-ms/ore-ms-research/physics-sil/target-scene-validation
out_parent=${1:-/root/ore-ms-artifacts}
mkdir -p "$out_parent"
output=$(mktemp -d "$out_parent/t58.XXXXXX")
printf 'Host evidence: %s\n' "$output"
scratch=$(docker exec "$kit_container" mktemp -d /tmp/ore-ms-t58.XXXXXX)
printf 'Container scratch: %s\n' "$scratch"

snapshot() {
    docker inspect --format '{{.Name}} {{.State.Pid}} {{.State.StartedAt}} {{.RestartCount}}' \
        "$kit_container" airstack-robot-desktop-1 airstack-gcs-1
}

(cd "$repo/ore-ms/ore-ms-research/physics-sil/target-scene-validation" && sha256sum -c SOURCE_SHA256SUMS.txt)
snapshot > "$output/services-before.txt"
docker inspect --format '{{.Image}}' "$kit_container" > "$output/isaac-image-id.txt"
docker exec -e PYTHONDONTWRITEBYTECODE=1 "$kit_container" timeout --kill-after=15s 150s \
    /isaac-sim/python.sh "$study/capture.py" "$scratch/capture" > "$output/kit.log" 2>&1 || {
    docker cp "$kit_container:$scratch/capture" "$output/capture" || true
    snapshot > "$output/services-after.txt"
    exit 2
}
snapshot > "$output/services-after.txt"
cmp "$output/services-before.txt" "$output/services-after.txt"
docker cp "$kit_container:$scratch/capture" "$output/capture"

# The gate uses the sensor side only. USD truth is computed separately after it exits.
docker exec "$kit_container" sh -c '/isaac-sim/kit/python/bin/python3 -B "$1" "$2" > "$3"' _ \
    "$study/qualify_m10.py" "$scratch/capture" "$scratch/m10-admission.json"
docker cp "$kit_container:$scratch/m10-admission.json" "$output/m10-admission.json"
docker exec "$kit_container" bash -c '
    usd=$(find /isaac-sim/extscache -maxdepth 1 -type d -name "omni.usd.libs-*")
    env LD_LIBRARY_PATH="$usd/bin" PYTHONPATH="$usd" /isaac-sim/kit/python/bin/python3 -B "$1"
' _ "$study/truth.py" > "$output/truth.json"
docker exec -i "$kit_container" /isaac-sim/kit/python/bin/python3 -B "$study/audit.py" \
    "$scratch/capture" "$scratch/m10-admission.json" < "$output/truth.json" > "$output/verification.json"
(cd "$output" && find . -type f ! -name SHA256SUMS.txt -print0 | sort -z | xargs -0 sha256sum > SHA256SUMS.txt)
cat "$output/verification.json"
