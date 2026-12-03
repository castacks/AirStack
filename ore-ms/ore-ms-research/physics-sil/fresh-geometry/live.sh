#!/usr/bin/env bash
# Run only with separate Director authorization. This script starts Isaac.
set -euo pipefail
preflight=false
if [[ ${1:-} == --preflight ]]; then
  preflight=true
  shift
fi
if [[ $# != 4 || -z $1 || ! $2 =~ ^[A-Za-z0-9][A-Za-z0-9_-]{0,63}$ || ! $3 =~ ^GPU-[0-9a-fA-F-]+$ ]]; then
  echo "Usage: live.sh [--preflight] APPROVAL_ID RUN_ID GPU_UUID NEW_SCRATCH_DIRECTORY" >&2
  exit 2
fi
approval=$1
run_id=$2
gpu=$3
scratch=$(realpath -m "$4")
here=$(cd "$(dirname "$0")" && pwd)
research=$(cd "$here/../.." && pwd)
image='airlab-docker.andrew.cmu.edu/airstack/airstack@sha256:ba2402ec4f389fad6552d79e87871131c587d090963d1d894539016904f3e697'
config='sha256:b45a696338c10c984487b9b91a215b20c579afabc1f00a216dc43dacfb76bacd'
[[ $(docker image inspect "$image" --format '{{.Id}} {{.Architecture}}') == "$config amd64" ]]

umask 022
mkdir "$scratch"
mkdir "$scratch/input" "$scratch/run"
chown 1234:1234 "$scratch/run"
files=(physics-sil/fresh-geometry/{capture.py,verify.py,persist.py,stage.usda,live.sh}
       static-isaac-{recorder-r2/recorder.py,annotator-r3/{capture_one_r3.py,readiness.py,supervise_r3.py,validate_mounts.py}}
       static-isaac-geometry-r4/{capture_r4.py,clock_probe_r4.py,review_r4.py}
       static-isaac-receipt/fixture.json m04/geometry.py)
(cd "$research" && cp --parents "${files[@]}" "$scratch/input")
# The reused R4 module reads this root-level path at import time.
cp "$scratch/input/static-isaac-receipt/fixture.json" "$scratch/input/fixture.json"
files+=(fixture.json)
cp -a "$scratch/input" "$scratch/run/input"
(cd "$scratch/input" && sha256sum "${files[@]}") > "$scratch/run/source.sha256"
git -C "$research" rev-parse HEAD > "$scratch/run/source-commit.txt"
printf '%s\n%s\n%s\n' "$image" "$config" "$gpu" > "$scratch/run/platform.txt"

snapshot() {
  docker ps -q --no-trunc | sort | xargs -r docker inspect \
    --format '{{.Id}} {{.Image}} {{.State.StartedAt}} {{.RestartCount}} {{.State.Status}}'
}
snapshot > "$scratch/run/operational-before.txt"
cid=$(docker create --pull never --name "ore-ms-t13-$run_id" --network none --ipc private \
  --read-only --cap-drop ALL --security-opt no-new-privileges --user 1234:1234 --gpus "device=$gpu" \
  --env NVIDIA_DRIVER_CAPABILITIES=graphics,utility,compute --env ACCEPT_EULA=Y --env PRIVACY_CONSENT=N \
  --env HOME=/tmp/t13 --env XDG_CACHE_HOME=/tmp/t13/cache --env PYTHONDONTWRITEBYTECODE=1 \
  --tmpfs /tmp:rw,exec,nosuid,nodev,size=6g --shm-size 2g \
  --mount "type=bind,src=$scratch/input,dst=/capture-input,readonly" \
  --mount "type=bind,src=$scratch/run,dst=/capture-output" \
  --workdir /tmp --entrypoint /bin/bash "$image" -ec \
  'mkdir -p /tmp/t13; exec /isaac-sim/python.sh /capture-input/physics-sil/fresh-geometry/capture.py "$@"' \
  t13 --approval "$approval" --run-id "$run_id" --output /capture-output/capture)
trap 'docker rm -f "$cid" >/dev/null' EXIT

docker inspect "$cid" --format '{{json .Mounts}}' > "$scratch/run/container-mounts.json"
python3 "$research/static-isaac-annotator-r3/validate_mounts.py" "$scratch/run/container-mounts.json" \
  "$scratch/input" "$scratch/run" --exact
docker inspect "$cid" --format '{{.Image}} {{.State.Status}} {{.HostConfig.NetworkMode}} {{.HostConfig.IpcMode}} {{.HostConfig.Privileged}} {{len .HostConfig.Devices}} {{.HostConfig.ReadonlyRootfs}} {{.Config.User}} {{json .HostConfig.CapDrop}} {{json .HostConfig.SecurityOpt}}' > "$scratch/run/stopped-inspection.txt"
[[ $(cat "$scratch/run/stopped-inspection.txt") == "$config created none private false 0 true 1234:1234 [\"ALL\"] [\"no-new-privileges\"]" ]]
if "$preflight"; then
  docker rm "$cid" >/dev/null
  trap - EXIT
  snapshot > "$scratch/run/operational-after.txt"
  cmp "$scratch/run/operational-before.txt" "$scratch/run/operational-after.txt"
  echo "Stopped-container preflight passed"
  exit 0
fi

status=0
timeout --kill-after=15s 180s docker start --attach "$cid" > "$scratch/run/worker.log" 2>&1 || status=$?
docker inspect "$cid" --format '{{json .State}}' > "$scratch/run/container-state.json"
docker rm -f "$cid" >/dev/null
trap - EXIT
snapshot > "$scratch/run/operational-after.txt"
(cd "$scratch/input" && sha256sum --strict -c "$scratch/run/source.sha256") > "$scratch/run/input-recheck.txt"
python3 - "$scratch/run" "$status" <<'PY'
import json
from pathlib import Path
import sys

root = Path(sys.argv[1])
state = json.loads((root / "container-state.json").read_text())
restored = (root / "operational-before.txt").read_bytes() == (root / "operational-after.txt").read_bytes()
result = {"exit_code": state["ExitCode"], "oom_killed": state["OOMKilled"], "restored": restored,
          "attached_exit_code": int(sys.argv[2]), "exited": state["Status"] == "exited"}
(root / "host-result.json").write_text(json.dumps(result, sort_keys=True) + "\n")
raise SystemExit(0 if restored and result["exited"] and not result["oom_killed"]
                 and not (result["exit_code"] or result["attached_exit_code"]) else 2)
PY
