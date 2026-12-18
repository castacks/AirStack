#!/bin/bash
set -eo pipefail
out=$1
robot=$(docker inspect -f "{{.Id}}" uavon-robot)
cd "$(dirname "$0")"
flight() {
    docker exec uavon-robot bash /root/AirStack/simulation/ms-airsim/uavon/flight.sh "$@"
}
for i in $(seq 1 80); do
    if grep -qE 'clouds [1-9][0-9]* +grids [1-9]' "$out/diagnostics.log" && grep -q 'launch origin' "$out/origin.log"; then break; fi
    sleep 1
done
grep -qE 'clouds [1-9][0-9]* +grids [1-9]' "$out/diagnostics.log" && grep -q 'launch origin' "$out/origin.log" || exit 1
if [[ ${UAVON_LIDAR:-0} == 1 ]]; then
    for i in $(seq 1 30); do
        if grep -qsE 'Lidar points .*subscribers [1-9]' "$out/lidar.log"; then break; fi
        sleep 1
    done
    grep -qsE 'Lidar points .*subscribers [1-9]' "$out/lidar.log" || { tail "$out/lidar.log"; exit 1; }
fi
flight mode 1
finish() {
    status=$?
    if [[ $(docker inspect -f "{{.Id}}" uavon-robot 2>/dev/null) != "$robot" ]]; then return; fi
    if (( status != 0 )); then echo "Search interrupted — see eval.log and diagnostics.log" >> "$out/live.log"; fi
    docker stop -t 2 uavon-rayfronts >/dev/null 2>&1 || true
    flight mode 1 || true
}
trap finish EXIT
# Load both models on the ground. Mapping is gated on the post-hover query,
# so model initialization cannot leave the aircraft drifting at altitude.
bash launch.sh raven
for i in $(seq 1 240); do
    if [[ $(docker inspect -f "{{.State.Running}}" uavon-rayfronts) != true ]]; then tail -15 "$out"/policy/*.log; exit 1; fi
    if grep -qs 'Ready for query' "$out/policy/raven.log" && grep -qs 'model loaded!' "$out/policy/lvlm.log"; then break; fi
    sleep 1
done
grep -qs 'Ready for query' "$out/policy/raven.log" && grep -qs 'model loaded!' "$out/policy/lvlm.log" || exit 1
climb=$(docker exec uavon-sim python3 /ms/uavon/climb.py)
docker exec -d uavon-robot bash -c 'source /opt/ros/jazzy/setup.bash; python3 /root/AirStack/simulation/ms-airsim/uavon/target.py >/out/target.log 2>&1'
echo "CLIMB  $climb m" >> "$out/diagnostics.log"
bagtool=/root/AirStack/simulation/ms-airsim/uavon/bag.py
if [[ ${UAVON_RECORD:-0} = 1 ]]; then
    docker exec -d uavon-robot bash -c "source /opt/ros/jazzy/setup.bash; source /root/AirStack/robot/ros_ws/install/setup.bash; exec python3 $bagtool record >/out/bag.log 2>&1"
    for i in $(seq 1 30); do
        if grep -q 'Subscribed to topic.*uavon/scores' "$out/bag.log" 2>/dev/null; then break; fi
        sleep 1
    done
    grep -q 'Subscribed to topic.*uavon/scores' "$out/bag.log" || { tail "$out/bag.log"; exit 1; }
fi
flight takeoff "$climb" | tee "$out/takeoff.log" | tee -a "$out/diagnostics.log"
if [[ ${UAVON_DIRECT:-0} == 1 ]]; then
    echo "Direct approach — diagnostic only, no benchmark score" >> "$out/live.log"
    docker exec uavon-sim bash -c 'source /opt/ros/jazzy/setup.bash; python3 -u /ms/uavon/direct.py' >"$out/direct.log" 2>&1
    exit 0
fi
echo "Waiting for search" >> "$out/live.log"
docker exec uavon-sim bash -c 'source /opt/ros/jazzy/setup.bash; python3 -u /ms/uavon/evaluate.py' >"$out/eval.log" 2>&1
if [[ ${UAVON_RECORD:-0} = 1 ]]; then
    docker exec uavon-robot bash -c 'kill -INT "$(cat /out/bag.pid)"'
    for i in $(seq 1 60); do test -s "$out/bag/metadata.yaml" && break; sleep 1; done
    if grep -q '^RESULT .*"collision": true' "$out/eval.log"; then
        rm -rf -- "${out:?}/bag"
    else
        docker exec uavon-robot bash -c "source /opt/ros/jazzy/setup.bash; python3 $bagtool verify" >"$out/bag-check.json"
    fi
fi
python3 - "$out/eval.log" <<'PY' | tee -a "$out/live.log"
import sys,json
r=json.loads(open(sys.argv[1]).readlines()[-1].removeprefix("RESULT "))
print("Search ended —", "collision" if r["collision"] else "target visit" if r["stop"] else "budget reached")
PY
