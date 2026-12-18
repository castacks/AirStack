#!/bin/bash
# One prepared AirStack workspace per environment. Publish only closed bags.
set -eo pipefail
export -n AIRLAB_STORAGE_USER AIRLAB_STORAGE_PASS AIRLAB_STORAGE_HOST
cd "$(dirname "$0")/../.."
tool="$PWD/simulation/ms-airsim/uavon"
: "${UAVON_CACHE:?}" "${RUN_ID:?}" "${SCENE:?}"
export UAVON_BATCH=1 UAVON_RECORD=1 MS_AIRSIM_HEADLESS=true UAVON_INPUT=rgb-normalized
export UAVON_LIDAR="${UAVON_LIDAR:-1}"
echo "MIGHTY AirSim lidar enabled=$UAVON_LIDAR"
export RAVEN_VOX_SIZE=0.5 RAVEN_DEPTH_LIMIT=20 RAVEN_FRAME_SKIP=5 RAVEN_LOW_MEM=1
mapfile -t cards < <(nvidia-smi --query-gpu=uuid --format=csv,noheader)
if (( ${#cards[@]} != 2 )); then echo "Expected exactly two visible GPUs"; exit 1; fi
export SIM_GPUS="device=${cards[0]}" LVLM_GPU="${cards[0]}" RAYFRONTS_GPU="${cards[1]}"
echo "AirSim + LVLM $LVLM_GPU, RayFronts $RAYFRONTS_GPU"
test "$(git -C "$UAVON_CACHE/models/RAVEN" rev-parse HEAD)" = a91a5143fc998b7000970b29a62475f58ab8b2f0
root="/osmo/run/attempts/$RUN_ID"
dest="/volume4/dsta/raven-ablations/$RUN_ID"
mkdir -p "$root"
echo "Results $dest"
transfer() {
    local folder=$1
    for backoff in 2 8 30 60 120; do
        if SSHPASS="$AIRLAB_STORAGE_PASS" sshpass -e rsync -rt --partial --timeout=600 \
            --no-owner --no-group --no-perms --omit-dir-times \
            -e 'ssh -o HostKeyAlias=airlab-storage.andrew.cmu.edu -o StrictHostKeyChecking=yes -o UserKnownHostsFile=/tmp/uavon/nas_known_hosts -o ConnectTimeout=20' \
            "$folder" "$AIRLAB_STORAGE_USER@$AIRLAB_STORAGE_HOST:$dest/"; then
            echo "NAS verified $(basename "$folder")"
            return 0
        fi
        sleep "$backoff"
    done
    return 1
}
meta="$root/manifest"
mkdir -p "$meta"
cp "$UAVON_CACHE/$SCENE.json" "$meta"
git rev-parse HEAD >"$meta/airstack.txt"
python3 - "$meta/$SCENE.json" > "$meta/ids" <<'PY'
import sys,json
rows=json.load(open(sys.argv[1]))
ids=[int(r['episode_id']) for r in rows]
assert ids and len(set(ids))==len(ids)
print(*ids,sep='\n')
PY
mapfile -t pending < "$meta/ids"
declare -A hit=()
collisions=0
for id in ${PRIOR_COLLISIONS:-}; do
    grep -Fxq "$id" "$meta/ids"
    hit[$id]=1
    collisions=$((collisions+1))
    echo "$id" >> "$meta/previous-collisions"
done
echo "$SCENE ${#pending[@]} static episodes"
transfer "$meta"
cleanup() {
    bash "$tool/launch.sh" down
}
trap cleanup EXIT
final_collisions=()
completed=0
declare -A incomplete=()
failed=()
for ((pass=1; ${#pending[@]}; pass++)); do
    retry=()
    for id in "${pending[@]}"; do
        attempt=$pass
        if grep -Fxqs "$id" "$meta/previous-collisions"; then attempt=$((pass+1)); fi
        export EPISODE=$id RAVEN_SEED=$((16+attempt))
        export OUT="$root/episode-$id-attempt-$attempt"
        mkdir -p "$OUT"
        git rev-parse HEAD > "$OUT/airstack.txt"
        echo "START $SCENE $id attempt $attempt seed $RAVEN_SEED $(date -Is)"
        cleanup
        bash "$tool/launch.sh" run >"$OUT/launch.log" 2>&1 &
        proc=$!
        while kill -0 "$proc" 2>/dev/null; do
            for j in $(seq 1 20); do kill -0 "$proc" 2>/dev/null || break; sleep 1; done
            tail -1 "$OUT/live.log" 2>/dev/null || true
            tail -1 "$OUT/eval.log" 2>/dev/null || true
        done
        rc=0
        wait "$proc" || rc=$?
        cleanup
        result="$OUT/eval.log"
        if grep -qs '^RESULT .*"collision": true' "$result"; then
            rm -rf -- "$OUT/bag"
            echo "COLLISION $id removed recording"
            collisions=$((collisions+1))
            if [[ ${hit[$id]:-0} == 1 ]]; then
                final_collisions+=("$id")
                echo "FINAL COLLISION $SCENE $id after retry" | tee "$OUT/final-collision.txt"
            else
                hit[$id]=1
                retry+=("$id")
            fi
        elif [[ $rc != 0 || ! -s $OUT/bag-check.json ]] || ! grep -qs '^RESULT .*"collision": false' "$result"; then
            rm -rf -- "$OUT/bag"
            echo "INCOMPLETE $id rc=$rc"
            for log in launch ue px4 lidar bag takeoff diagnostics policy/raven policy/lvlm eval; do
                tail -5 "$OUT/$log.log" 2>/dev/null | cut -c1-240 || true
            done
            # Terrain, spawn or controller failure belongs to this episode.
            # Retry separately from the collision budget, never loop forever.
            if [[ ${incomplete[$id]:-0} == 1 ]]; then
                failed+=("$id")
                echo "FINAL INCOMPLETE $SCENE $id after retry" | tee "$OUT/final-incomplete.txt"
            else
                incomplete[$id]=1
                retry+=("$id")
            fi
        else
            echo "BAG OK $id $(du -sh "$OUT/bag" |cut -f1)"
            cat "$OUT/bag-check.json"
            completed=$((completed+1))
        fi
        transfer "$OUT"
        rm -rf -- "$OUT/bag"
        echo "PROGRESS $SCENE $completed complete $collisions collisions"
    done
    pending=("${retry[@]}")
    echo "Pending ${pending[*]}"
done
echo "FINISHED $SCENE $completed complete $collisions collisions. Collided twice [${final_collisions[*]}]. Incomplete [${failed[*]}]"
