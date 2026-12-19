#!/bin/bash
# In the existing pinned Isaac container, with reviewed scratch inputs and a fresh output path.
set -eu
input=${1:?absolute staged input path}
output=${2:?fresh absolute output path}
mkdir "$output" "$output/cadence"
cd /isaac-sim
bridge=/isaac-sim/exts/isaacsim.ros2.bridge/jazzy
export ROS_DISTRO=jazzy ROS_DOMAIN_ID=91 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp PYTHONDONTWRITEBYTECODE=1
export LD_LIBRARY_PATH="$bridge/lib"
export PYTHONPATH="$input/r4:$input/annotator:$input/recorder:$bridge/rclpy"
export T110_INPUT="$input" T110_OUTPUT="$output"
run() {
    local phase=$1 limit=$2 status=0
    shift 2
    { time timeout -k 15s "$limit" ./python.sh "$@"; } >"$output/$phase.log" 2>&1 || status=$?
    printf '%s\n' "$status" >"$output/$phase-exit.txt"
}
run replay 480s "$input/record.py" "$input/stage.usda" "$output/replay" --portable --portable-root "$output/kit-replay"
run cadence 240s -c 'from os import environ; from pathlib import Path; from explicit_clock_r4 import main; main(Path(environ["T110_OUTPUT"])/"cadence", Path(environ["T110_INPUT"])/"stage.usda", cadence=True)' --portable --portable-root "$output/kit-cadence"
run wp03 180s "$input/wp03.py" "$input/stage.usda" "$output/wp03" --portable --portable-root "$output/kit-wp03"
run native 160s "$input/native_clock.py" "$input/stage.usda" "$output/native" --portable --portable-root "$output/kit-native"
