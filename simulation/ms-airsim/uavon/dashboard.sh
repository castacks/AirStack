#!/bin/bash
set -eo pipefail
out=$1
touch "$out/diagnostics.log"
echo "Waiting for takeoff" > "$out/live.log"
if [[ -n ${DISPLAY:-} && ${MS_AIRSIM_HEADLESS:-false} != true ]] && command -v foxglove-studio >/dev/null && ! pgrep -x foxglove-studio >/dev/null; then
    foxglove-studio "foxglove://open?ds=foxglove-websocket&ds.url=ws%3A%2F%2F127.0.0.1%3A8765" >"$out/foxglove.log" 2>&1 &
fi
if [[ -n ${DISPLAY:-} && ${MS_AIRSIM_HEADLESS:-false} != true ]] && command -v gnome-terminal >/dev/null; then
    gnome-terminal --geometry=104x29+3320+830 --title='AirStack • UAV-ON • Live flight' -- tail --pid="$(docker inspect -f "{{.State.Pid}}" uavon-robot)" -n 25 -F "$out/live.log"
fi
docker exec -d uavon-robot bash -c 'source /opt/ros/jazzy/setup.bash; source /root/AirStack/robot/ros_ws/install/setup.bash; python3 -u /root/AirStack/simulation/ms-airsim/uavon/monitor.py >>/out/diagnostics.log 2>&1'
