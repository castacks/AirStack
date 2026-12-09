#!/bin/bash
# Project AirSim container entrypoint.
#
# Order matters (and is why this is one script, not independent services):
#   1. resolve the environment and generate the scene (+ airstack_meta.json)
#   2. build the ROS workspace (pas_ros_bridge: C++ bridge + scene loader)
#   3. launch the packaged UE5 environment (tmux window `pas`)
#   4. wait for its services port, then load the scene (window `loader`)
#   5. let sensors settle, then start one PX4 SITL per robot (robot_<i>_px4) —
#      PX4 must start AFTER the scene exists, and restart whenever it reloads
#   6. start the ONE ROS 2 bridge process for all robots (window `bridge`) —
#      Project AirSim's topic socket admits a single client, so per-robot
#      bridge processes are impossible.
set -euo pipefail

NUM_ROBOTS="${NUM_ROBOTS:-1}"
AUTOLAUNCH="${AUTOLAUNCH:-true}"
PROJECT_AIRSIM_HEADLESS="${PROJECT_AIRSIM_HEADLESS:-false}"
# vulkan (default) | null — `null` runs UE with -nullrhi: no rendering at all
# (no cameras, no GPU LiDAR) but physics, PX4 lockstep and the clock work, so
# flight-only checks can run without a GPU.
PROJECT_AIRSIM_RENDER="${PROJECT_AIRSIM_RENDER:-vulkan}"
PROJECT_AIRSIM_PX4_START_DELAY="${PROJECT_AIRSIM_PX4_START_DELAY:-3}"
PROJECT_AIRSIM_TOPICS_PORT="${PROJECT_AIRSIM_TOPICS_PORT:-8989}"
PROJECT_AIRSIM_SERVICES_PORT="${PROJECT_AIRSIM_SERVICES_PORT:-8990}"
PROJECT_AIRSIM_STARTUP_TIMEOUT="${PROJECT_AIRSIM_STARTUP_TIMEOUT:-1800}"
ENV_MOUNT=/project-airsim-env
FETCH_ENV=/root/AirStack/simulation/project-airsim/assets/envs/fetch_env.sh
CONFIG_DIR=/root/project-airsim/config
GEN_DIR=/root/project-airsim/generated
PX4_ROOT=/root/PX4-Autopilot
SESSION=project-airsim

log() { echo "[project-airsim] $*"; }

# The tmux session is created right before Unreal launches (or idle, without
# autolaunch): an empty `pas` pane during the bridge build reads as a crashed
# pane to the liveliness check.
new_session() {
    tmux new -d -s "$SESSION" -n pas
    # Room for the centered window list (pas, loader, robot_<i>_px4, bridge).
    tmux set-option -t "$SESSION" status-right ''
}

# An explicit launcher bypasses the catalog. The release-scene fetch runs in
# tmux. AirLab packages are resolved first so scene generation can use their
# spawn metadata and a download failure can stop startup immediately.
FETCH_PREFIX=""
if [ -z "${PROJECT_AIRSIM_BINARY_PATH:-}" ]; then
    PROJECT_AIRSIM_ENV="${PROJECT_AIRSIM_ENV:-blocks}"
    ENV_NAME="$(bash "$FETCH_ENV" --name "$PROJECT_AIRSIM_ENV")" || exit 1
    if [[ "$ENV_NAME" == airlab/* ]]; then
        PROJECT_AIRSIM_BINARY_PATH="$(ENVS_DIR="$ENV_MOUNT" bash "$FETCH_ENV" --launcher "$PROJECT_AIRSIM_ENV")"
        if [ "$AUTOLAUNCH" = true ]; then
            ENVS_DIR="$ENV_MOUNT" bash "$FETCH_ENV" "$PROJECT_AIRSIM_ENV"
            if [ -z "${PROJECT_AIRSIM_SPAWN_ORIGIN:-}" ]; then
                PROJECT_AIRSIM_SPAWN_ORIGIN="$(ENVS_DIR="$ENV_MOUNT" bash "$FETCH_ENV" --origin "$PROJECT_AIRSIM_ENV")"
                export PROJECT_AIRSIM_SPAWN_ORIGIN
            fi
        fi
    else
        # The launcher file name is only known after extracting a release zip.
        PROJECT_AIRSIM_BINARY_PATH='$(ENVS_DIR='"$ENV_MOUNT"' bash '"$FETCH_ENV"' --launcher '"$PROJECT_AIRSIM_ENV"')'
        FETCH_PREFIX="ENVS_DIR=$ENV_MOUNT bash $FETCH_ENV $PROJECT_AIRSIM_ENV && "
    fi
elif [ ! -f "$PROJECT_AIRSIM_BINARY_PATH" ]; then
    echo "ERROR: PROJECT_AIRSIM_BINARY_PATH=$PROJECT_AIRSIM_BINARY_PATH does not exist." >&2
    echo "Extract the environment into the mounted volume, or unset PROJECT_AIRSIM_BINARY_PATH to auto-fetch one (PROJECT_AIRSIM_ENV, default blocks)." >&2
    exit 1
fi

# 1. Scene generation (fails fast on bad physics names / numbers / fleets).
#    Clear load markers first: a restarted container keeps its filesystem.
rm -f "$GEN_DIR/.scene_loaded" "$GEN_DIR/.scene_failed"
python3 "$CONFIG_DIR/generate_scene.py" --out "$GEN_DIR" --airstack-root /root/AirStack
NUM_ROBOTS="$(python3 -c 'import json,sys; print(len(json.load(open(sys.argv[1]))["robots"]))' "$GEN_DIR/airstack_meta.json")"

if [ "$AUTOLAUNCH" != "true" ]; then
    log "AUTOLAUNCH=$AUTOLAUNCH — environment resolved to $PROJECT_AIRSIM_BINARY_PATH; nothing started."
    new_session
    exec sleep infinity
fi

# 2. Build the bridge workspace (links the image's /opt/projectairsim client).
log "building ros_ws (pas_ros_bridge)..."
# (ROS setup scripts read unset variables: relax nounset while sourcing.)
(set +u; cd /root/ros_ws && source /opt/ros/jazzy/setup.bash && \
    colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release)

# 3. Unreal.
UE_FLAGS="-nosound -unattended -nopause -NoSplash -log"
UE_FLAGS+=" -topicsport=$PROJECT_AIRSIM_TOPICS_PORT -servicesport=$PROJECT_AIRSIM_SERVICES_PORT"
case "$PROJECT_AIRSIM_RENDER" in
    vulkan) UE_FLAGS+=" -vulkan"
            if [ "$PROJECT_AIRSIM_HEADLESS" = "true" ]; then UE_FLAGS+=" -RenderOffScreen"; fi ;;
    null)   UE_FLAGS+=" -nullrhi" ;;
    *) echo "ERROR: PROJECT_AIRSIM_RENDER must be vulkan or null (got '$PROJECT_AIRSIM_RENDER')" >&2; exit 1 ;;
esac
# Unreal runs as `pas` with HOME=/home/pas so it has a writable user dir
# (~/.config/Epic/<Project>/Saved) for its saved config and crash reports.
log "launching $PROJECT_AIRSIM_BINARY_PATH $UE_FLAGS"
new_session
tmux send-keys -t "$SESSION:pas" \
    "${FETCH_PREFIX}sudo -E -u pas HOME=/home/pas $PROJECT_AIRSIM_BINARY_PATH $UE_FLAGS" ENTER

# 4. Wait for the services port (includes any first-launch env download).
log "waiting for Project AirSim services port $PROJECT_AIRSIM_SERVICES_PORT (timeout ${PROJECT_AIRSIM_STARTUP_TIMEOUT}s)..."
deadline=$((SECONDS + PROJECT_AIRSIM_STARTUP_TIMEOUT))
until nc -z 127.0.0.1 "$PROJECT_AIRSIM_SERVICES_PORT" 2>/dev/null; do
    if [ "$SECONDS" -ge "$deadline" ]; then
        echo "ERROR: Project AirSim did not open port $PROJECT_AIRSIM_SERVICES_PORT within ${PROJECT_AIRSIM_STARTUP_TIMEOUT}s — see the 'pas' tmux window." >&2
        exec sleep infinity
    fi
    sleep 1
done
log "services port open after ${SECONDS}s; loading scene"

tmux new-window -t "$SESSION" -n loader
tmux send-keys -t "$SESSION:loader" \
    "source /root/ros_ws/install/setup.bash && ros2 run pas_ros_bridge pas_scene_loader --scene $GEN_DIR/scene_airstack.jsonc --port-topics $PROJECT_AIRSIM_TOPICS_PORT --port-services $PROJECT_AIRSIM_SERVICES_PORT && touch $GEN_DIR/.scene_loaded || touch $GEN_DIR/.scene_failed" ENTER
until [ -e "$GEN_DIR/.scene_loaded" ] || [ -e "$GEN_DIR/.scene_failed" ]; do sleep 1; done
if [ -e "$GEN_DIR/.scene_failed" ]; then
    echo "ERROR: scene load failed — see the 'loader' tmux window." >&2
    exec sleep infinity
fi
# The loader is one-shot: tag its now-idle pane 'shell' so health checks
# (tests/system/test_liveliness.py) don't read it as a crashed process.
tmux select-pane -t "$SESSION:loader" -T shell

# 5. PX4 SITL per robot. Too short a settle → PX4 snapshots a bad local
#    origin (altitude offset) — same lesson as the legacy AirSim container.
log "waiting ${PROJECT_AIRSIM_PX4_START_DELAY}s for sensors to settle before PX4"
sleep "$PROJECT_AIRSIM_PX4_START_DELAY"
for i in $(seq 1 "$NUM_ROBOTS"); do
    inst="/root/px4_instance_$i"
    # Fresh instance dir every launch: PX4 SITL persists parameters there,
    # and a restarted container must not inherit hand-set params.
    rm -rf "$inst" && mkdir -p "$inst"
    window="robot_${i}_px4"
    tmux new-window -t "$SESSION" -n "$window"
    # PX4_PARAM_* env overrides (honoured by PX4 >= 1.14 rcS): Project
    # AirSim's own parameter push travels its (decoy) control link and never
    # reaches PX4, so set them PX4-side. CBRK_SUPPLY_CHK: PAS's HIL stream
    # carries no power-supply status ("system power unavailable").
    tmux send-keys -t "$SESSION:$window" \
        "cd $inst && PX4_SIM_MODEL=none_iris PX4_PARAM_NAV_RCL_ACT=0 PX4_PARAM_NAV_DLL_ACT=0 PX4_PARAM_COM_OBL_RC_ACT=5 PX4_PARAM_MAV_1_BROADCAST=1 PX4_PARAM_CBRK_SUPPLY_CHK=894281 $PX4_ROOT/build/px4_sitl_default/bin/px4 $PX4_ROOT/ROMFS/px4fmu_common -s $PX4_ROOT/ROMFS/px4fmu_common/init.d-posix/rcS -i $i" ENTER
done

# 6. The single bridge process (all robots, one DDS domain per robot).
tmux new-window -t "$SESSION" -n bridge
tmux send-keys -t "$SESSION:bridge" \
    "source /root/ros_ws/install/setup.bash && ros2 run pas_ros_bridge pas_ros_bridge --meta $GEN_DIR/airstack_meta.json --port-topics $PROJECT_AIRSIM_TOPICS_PORT --port-services $PROJECT_AIRSIM_SERVICES_PORT --lidar-frame ${PROJECT_AIRSIM_LIDAR_FRAME:-sensor}" ENTER

log "up: $NUM_ROBOTS robot(s); attach with: docker exec -it project-airsim tmux attach -t $SESSION"
exec sleep infinity
