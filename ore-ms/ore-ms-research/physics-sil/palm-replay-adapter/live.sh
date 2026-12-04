#!/usr/bin/env bash
# Offline validation starts only CPython/OpenUSD. --live starts Isaac and needs separate authorization.
set -euo pipefail
image='airlab-docker.andrew.cmu.edu/airstack/airstack@sha256:ba2402ec4f389fad6552d79e87871131c587d090963d1d894539016904f3e697'
config='sha256:b45a696338c10c984487b9b91a215b20c579afabc1f00a216dc43dacfb76bacd'
here=$(cd "$(dirname "$0")" && pwd)
mode=${1:-}
gpu_args=()
audit_args=()
approval=
gpu=
stopped_only=false
case "$mode" in
  --offline-container)
    [[ $# == 3 ]]
    run_id=$2
    scratch=$(realpath -m "$3")
    mode=offline
    ;;
  --live-preflight)
    [[ $# == 4 && $3 =~ ^GPU-[0-9a-fA-F-]+$ ]]
    run_id=$2
    gpu=$3
    scratch=$(realpath -m "$4")
    mode=live
    stopped_only=true
    gpu_args=(--gpus "device=$gpu")
    ;;
  --live)
    [[ $# == 5 && -n $2 && $4 =~ ^GPU-[0-9a-fA-F-]+$ ]]
    approval=$2
    run_id=$3
    gpu=$4
    scratch=$(realpath -m "$5")
    mode=live
    gpu_args=(--gpus "device=$gpu")
    audit_args=(--live-approval "$approval")
    ;;
  *)
    printf '%s\n' "Usage: $0 --offline-container RUN_ID NEW_SCRATCH" \
      "       $0 --live-preflight RUN_ID GPU_UUID NEW_SCRATCH" \
      "       $0 --live DIRECTOR_APPROVAL RUN_ID GPU_UUID NEW_SCRATCH" >&2
    exit 2
    ;;
esac
[[ $run_id =~ ^[A-Za-z0-9][A-Za-z0-9_-]{0,59}$ && $scratch != *,* ]]
[[ $(docker image inspect "$image" --format '{{.Id}} {{.Architecture}}') == "$config amd64" ]]
(cd "$here" && sha256sum --strict -c INPUT_SHA256SUMS.txt)
umask 022
mkdir "$scratch"
mkdir "$scratch/input" "$scratch/output"
chown 1234:1234 "$scratch/output"
cp "$here"/{audit,consumer,contract,observer,run,verifier,writer}.py "$here/stage.usda" "$scratch/input/"
cp "$here/../palm-replay-readiness/fixture.json" "$scratch/input/fixture.json"
awk '$2 ~ /^(audit|consumer|contract|observer|run|verifier|writer)\.py$|^stage\.usda$/ {print}' \
  "$here/INPUT_SHA256SUMS.txt" > "$scratch/input/SHA256SUMS"
awk '$2 == "../palm-replay-readiness/fixture.json" {print $1, " fixture.json"}' \
  "$here/INPUT_SHA256SUMS.txt" >> "$scratch/input/SHA256SUMS"
(cd "$scratch/input" && sha256sum --strict -c SHA256SUMS)
printf '%s\n' "$image" "$config" > "$scratch/image.txt"
sha256sum "$here/INPUT_SHA256SUMS.txt" > "$scratch/seal.txt"
git -C "$here" rev-parse HEAD > "$scratch/source-commit.txt"
if [[ $mode == live ]]; then
  nvidia-smi -i "$gpu" --query-gpu=uuid,name,driver_version,memory.free --format=csv,noheader > "$scratch/gpu.txt"
fi

snapshot() {
  docker ps -q --no-trunc | sort | xargs -r docker inspect \
    --format '{{.Id}} {{.Image}} {{.State.StartedAt}} {{.RestartCount}} {{.State.Status}}'
}

snapshot > "$scratch/operational-before.txt"
cid=
cleanup() {
  status=$?
  trap - EXIT
  if [[ -n $cid ]]; then
    docker rm -f "$cid" > "$scratch/removal.txt" || status=1
  fi
  snapshot > "$scratch/operational-after.txt" || status=1
  cmp "$scratch/operational-before.txt" "$scratch/operational-after.txt" || status=1
  exit "$status"
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM

cid=$(docker create --pull never --name "ore-ms-t37-$run_id" --label ore-ms.task=M11-SIL-T37 \
  --network none --ipc private --read-only --cap-drop ALL --security-opt no-new-privileges \
  --user 1234:1234 "${gpu_args[@]}" --env NVIDIA_DRIVER_CAPABILITIES=graphics,utility,compute \
  --env ACCEPT_EULA=Y --env PRIVACY_CONSENT=N --env HOME=/tmp/t37 --env XDG_CACHE_HOME=/tmp/t37/cache \
  --tmpfs /tmp:rw,exec,nosuid,nodev,size=6g --shm-size 2g --workdir /tmp \
  --mount "type=bind,src=$scratch/input,dst=/replay-input,readonly" \
  --mount "type=bind,src=$scratch/output,dst=/replay-output" \
  --entrypoint /bin/bash "$image" -ec '
    mkdir -p /tmp/t37
    (cd /replay-input && sha256sum --strict -c SHA256SUMS)
    if [[ $1 == live ]]; then
      exec /isaac-sim/python.sh -B /replay-input/run.py live /replay-input/fixture.json /replay-output/trace.json --approval "$2"
    fi
    usd=/isaac-sim/extscache/omni.usd.libs-1.0.1+69cbf6ad.lx64.r.cp311
    export PYTHONPATH="$usd"
    export LD_LIBRARY_PATH="$usd/bin:/isaac-sim/kit:/isaac-sim/kit/python/lib"
    exec /isaac-sim/kit/python/bin/python3 -B /replay-input/run.py offline /replay-input/fixture.json /replay-output/trace.json
  ' t37 "$mode" "$approval")
printf '%s\n' "$cid" > "$scratch/container-id.txt"
docker inspect "$cid" --format '{{.Image}} {{.State.Status}} {{.HostConfig.NetworkMode}} {{.HostConfig.IpcMode}} {{.HostConfig.Privileged}} {{len .HostConfig.Devices}} {{.HostConfig.ReadonlyRootfs}} {{.Config.User}} {{json .HostConfig.CapDrop}} {{json .HostConfig.SecurityOpt}}' > "$scratch/stopped.txt"
[[ $(cat "$scratch/stopped.txt") == "$config created none private false 0 true 1234:1234 [\"ALL\"] [\"no-new-privileges\"]" ]]
docker inspect "$cid" --format '{{json .Mounts}}' > "$scratch/mounts.json"
docker inspect "$cid" --format '{{json .HostConfig.DeviceRequests}}' > "$scratch/device-requests.json"
python3 - "$scratch" "$gpu" <<'PY'
import json
from pathlib import Path
import sys

scratch = Path(sys.argv[1])
mounts = json.loads((scratch / "mounts.json").read_bytes())
expected = {
    "/replay-input": (str(scratch / "input"), "bind", False),
    "/replay-output": (str(scratch / "output"), "bind", True),
}
if len(mounts) != 2 or {m["Destination"]: (m["Source"], m["Type"], m["RW"]) for m in mounts} != expected:
    raise SystemExit("unexpected worker mounts")
devices = json.loads((scratch / "device-requests.json").read_bytes())
gpu = sys.argv[2]
if gpu:
    if len(devices) != 1 or devices[0]["DeviceIDs"] != [gpu] or ["gpu"] not in devices[0]["Capabilities"]:
        raise SystemExit("unexpected GPU reservation")
elif devices:
    raise SystemExit("offline worker must have no GPU reservation")
PY

if "$stopped_only"; then
  printf '%s\n' "Stopped live container configuration verified. No worker started."
  exit 0
fi

status=0
timeout --kill-after=5s 295s docker start --attach "$cid" > "$scratch/worker.log" 2>&1 || status=$?
docker inspect "$cid" --format '{{json .State}}' > "$scratch/container-state.json"
printf '%s\n' "$status" > "$scratch/attach-status.txt"
[[ $status == 0 ]]
python3 - "$scratch/container-state.json" <<'PY'
import json
from pathlib import Path
import sys

state = json.loads(Path(sys.argv[1]).read_bytes())
if state["Status"] != "exited" or state["ExitCode"] or state["OOMKilled"]:
    raise SystemExit("worker did not exit cleanly")
PY
(cd "$scratch/input" && sha256sum --strict -c SHA256SUMS)
if [[ $mode == live ]]; then
  hash=$(sha256sum "$scratch/output/trace.json" | cut -d ' ' -f 1)
  rg -Fxq "T37_DURABLE_SHA256 $hash" "$scratch/worker.log"
fi
python3 -B "$scratch/input/audit.py" "$scratch/input/fixture.json" "$scratch/output/trace.json" \
  "${audit_args[@]}" > "$scratch/summary.json"
