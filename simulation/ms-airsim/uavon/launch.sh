#!/bin/bash
set -eo pipefail
cd "$(dirname "$0")/../../.."
source .env
ms="$PWD/simulation/ms-airsim"
tool="$ms/uavon"
repo="$PROJECT_DOCKER_REGISTRY/$PROJECT_NAME:v$VERSION"
cache="${UAVON_CACHE:-$ms/assets/scenes/uavon}"
scene=${SCENE:-Barnyard}
id=${EPISODE:-0}
out="${OUT:-$cache/runs/$scene-$id-$(date +%Y%m%d-%H%M%S)}"
export UAVON_LIDAR="${UAVON_LIDAR:-0}"
export UAVON_POINTS=front_stereo UAVON_FRAME=camera_left
if [[ $UAVON_LIDAR == 1 ]]; then
    export UAVON_POINTS=mighty_lidar UAVON_FRAME=base_link
fi
ros=(-e UAVON_LIDAR -e UAVON_POINTS -e UAVON_FRAME -e TZ="$(cat /etc/timezone 2>/dev/null || echo UTC)" -e ROS_DOMAIN_ID=1 -e ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST -e ROBOT_NAME=robot_1 -e RMW_IMPLEMENTATION=rmw_fastrtps_cpp)
start_sim() {
    if docker inspect uavon-sim >/dev/null 2>&1; then echo "Already launched. Use launch.sh down first." >&2; exit 1; fi
    test -d "$models/deps/msgpack" || { echo "Run launch.sh prepare first" >&2; exit 1; }
    python3 "$tool/data.py" "$cache" "$scene" "$id" "$out"
    if [[ ${UAVON_BATCH:-0} != 1 ]]; then
        mkdir -p "$out/share/ament_index/resource_index/packages" "$out/share/uavon_iris"
        touch "$out/share/ament_index/resource_index/packages/uavon_iris"
        if [[ -z ${IRIS_GLB:-} && ! -f "$cache/iris.glb" ]]; then
            uv run --no-project --with usd-core --with trimesh python "$tool/iris.py" "$cache/iris.glb"
        fi
        cp "${IRIS_GLB:-$cache/iris.glb}" "$out/share/uavon_iris/iris.glb"
    fi
    echo "$UAVON_POINTS" >"$out/planner_sensor.txt"
    echo "$out" > "$cache/last"
    auth=$(mktemp)
    if [[ ${MS_AIRSIM_HEADLESS:-false} != true ]]; then
        xauth nlist "$DISPLAY" | sed 's/^..../ffff/' | xauth -f "$auth" nmerge -
    fi
    docker run -d --init --name uavon-sim --gpus "${SIM_GPUS:-all}" -e DISPLAY -e MS_AIRSIM_HEADLESS \
        -e NVIDIA_DRIVER_CAPABILITIES=all "${ros[@]}" --ipc=shareable --shm-size=2g \
        -p 127.0.0.1:8765:8765 -v "$auth:/run/xauth:ro" -v /tmp/.X11-unix:/tmp/.X11-unix:ro \
        -v "$models/deps/msgpack:/fast/msgpack:ro" -e AIRSIM_CAM_WIDTH=448 -e AIRSIM_CAM_HEIGHT=448 -v "$ms:/ms:ro" -v "$out:/out" \
        -v "$cache/$scene:/scene:ro" --entrypoint bash "${repo}_ms-airsim" /ms/uavon/sim.sh
    rm -f "$auth"
}
shared=(--network container:uavon-sim --ipc container:uavon-sim "${ros[@]}" --init)
mounts=(-v "$PWD:/root/AirStack:ro" -v "$PWD/common/ros_packages:/root/AirStack/robot/ros_ws/src/common:ro"
        -v "$PWD/modules/asm_mighty:/root/AirStack/robot/ros_ws/src/modules/asm_mighty:ro")
start_robot() {
    local height
    height=$(docker exec uavon-sim python3 /ms/uavon/climb.py)
    python3 "$tool/bounds.py" "$PWD/modules/asm_mighty/mighty_bridge/config" "$out" "$height"
    docker run -d --name uavon-robot "${shared[@]}" "${mounts[@]}" -v "$out:/out" \
      -e NVIDIA_DRIVER_CAPABILITIES=all --gpus "${SIM_GPUS:-all}" -e SIM_IP=127.0.0.1 -e SIM_TYPE=ms-airsim \
      -e AIRSTACK_STACK_DIR=/root/AirStack/stacks/uav_on -e URDF_FILE=iris_stereo.ms-airsim.urdf \
      --entrypoint bash "${repo}_robot-x86-64_${DOCKER_IMAGE_BUILD_MODE}" -ec '
        source /opt/ros/jazzy/setup.bash
        source /root/AirStack/robot/ros_ws/install/setup.bash
        python3 /root/AirStack/simulation/ms-airsim/uavon/origin.py --ros-args -r __ns:=/robot_1 >/out/origin.log 2>&1 &
        python3 /root/AirStack/simulation/ms-airsim/uavon/adapter.py --ros-args -r __ns:=/robot_1 >/out/adapter.log 2>&1 &
        python3 /root/AirStack/simulation/ms-airsim/uavon/cloud.py --ros-args -r __ns:=/robot_1 >/out/cloud.log 2>&1 &
        python3 /root/AirStack/simulation/ms-airsim/uavon/display.py >/out/display.log 2>&1 &
        exec ros2 launch autonomy_bringup robot.launch.xml >/out/robot.log 2>&1'
    if [[ ${UAVON_BATCH:-0} = 1 ]]; then return; fi
    docker run -d --name uavon-foxglove -v "$out/share:/iris/share:ro" "${shared[@]}" "${mounts[@]}" --entrypoint bash "${repo}_gcs" -ec '
        source /opt/ros/jazzy/setup.bash
        source /root/AirStack/robot/ros_ws/install/setup.bash
        export AMENT_PREFIX_PATH="/iris:$AMENT_PREFIX_PATH"
        exec ros2 run foxglove_bridge foxglove_bridge --ros-args -p address:=0.0.0.0 -p port:=8765'
}
stop_all() {
    for name in uavon-rayfronts uavon-robot uavon-foxglove uavon-sim; do
        docker rm -f "$name" >/dev/null 2>&1 || true
    done
}
rf_image=airlab-docker.andrew.cmu.edu/airstack/airstack-rl-planner@sha256:7f2d29146832d52a9b5c897065badd14d872138d58defea783a296c27215cf1e
models=${UAVON_MODELS:-$cache/models}
raven=${RAVEN_DIR:-$models/RAVEN}
start_raven() {
    mkdir -p "$out/policy"
    local behaviors=rayfronts/behaviors
    local input=${UAVON_INPUT:-rgb}
    if [[ "$input" == bgr* && ${UAVON_DIRECT:-0} != 1 ]]; then
        echo "BGR comparisons require UAVON_DIRECT=1" >&2
        exit 1
    fi
    local overrides=()
    if [[ -f "$raven/config/raven.yaml" ]]; then
        [[ "$input" != bgr* ]] || { echo "Native RAVEN expects RGB"; exit 1; }
        overrides=(-v "$raven/config:/workspace/raven_config:ro")
        input=rgb-normalized
    else
        python3 "$tool/tuning.py" "$raven/RayFronts/rayfronts" "$out/policy" "$input"
        overrides=(
        -v "$out/policy/mapping_server_rosnode.py:/workspace/RayFronts/rayfronts/mapping_server_rosnode.py:ro"
        -v "$out/policy/geometry3d.py:/workspace/RayFronts/rayfronts/geometry3d.py:ro"
        -v "$out/policy/naradio.py:/workspace/RayFronts/rayfronts/image_encoders/naradio.py:ro"
        -v "$out/policy/voxel_behavior.py:/workspace/RayFronts/$behaviors/voxel_behavior.py:ro"
        -v "$out/policy/ray_behavior.py:/workspace/RayFronts/$behaviors/ray_behavior.py:ro"
        )
    fi
    echo "$input" > "$out/policy/input.txt"
    touch "$out/policy/raven.log" "$out/policy/lvlm.log"
    for part in . RayFronts LVLM; do echo "$part $(git -c "safe.directory=$(realpath "$raven/$part")" -C "$raven/$part" rev-parse HEAD)"; done | tee "$out/versions.txt"
    docker run -d --name uavon-rayfronts "${shared[@]}" --gpus all \
        -e UAVON_BATCH -e RAYFRONTS_GPU -e RAVEN_VOX_SIZE -e RAVEN_SEED -e UAVON_RAY_AUDIT -e RAVEN_FRAME_SKIP -e RAVEN_DEPTH_LIMIT="${RAVEN_DEPTH_LIMIT:-20}" \
        -e UAVON_DIRECT="${UAVON_DIRECT:-0}" -e LVLM_GPU -e RAVEN_LOW_MEM="${RAVEN_LOW_MEM:-1}" -e ISAAC_SIM_SCRIPT_NAME="${scene}_Launch.py" -e RAVEN_SIMULATOR=airsim \
        -v "$raven/RayFronts:/workspace/RayFronts:ro" -v "$raven/LVLM:/workspace/LVLM:ro" \
        -v "$out/mighty.yaml:/mighty.yaml:ro" \
        "${overrides[@]}" \
        -v "$models/build:/models/build:ro" -v "$models/deps:/models/deps:ro" \
        -v "$models/internvl:/models/internvl:ro" -v "$models/cold-cache:/root/.cache" \
        -v "$tool:/tool:ro" -v "$out/policy:/logs" -w /workspace/RayFronts \
        --entrypoint bash "$rf_image" /tool/sidecar.sh
}
wait_px4() {
    for i in $(seq 1 110); do
        if grep -q "Ready for takeoff" "$out/px4.log" 2>/dev/null; then return; fi
        sleep 1
    done
    echo "PX4 readiness timeout. See $out/px4.log" >&2; exit 1
}
case "${1:-up}" in
    prepare)
        bash "$tool/build.sh"
        mkdir -p "$models"
        if ! compgen -G "$models/build/rayfronts_cpp*.so" >/dev/null || [[ ! -s "$models/internvl/model.safetensors" || ! -d "$models/deps/msgpack" ]]; then
            docker run --rm -v "$models:/models" -v "$tool:/tool:ro" --entrypoint bash "$rf_image" /tool/prepare_raven.sh
        fi;;
    list) python3 "$tool/data.py" "$cache";;
    down) stop_all;;
    up) start_sim; wait_px4; start_robot;;
    run)
        test -f "$raven/RayFronts/run_mapping_server_rosnode.sh" && test -f "$raven/LVLM/internvl3.py" || {
            echo "Missing RAVEN submodules. Check RAVEN_DIR or run launch.sh prepare." >&2
            exit 1
        }
        start_sim
        wait_px4
        start_robot
        bash "$tool/dashboard.sh" "$out"
        bash "$tool/run_search.sh" "$out"
        if [[ ${UAVON_DIRECT:-0} == 1 ]]; then exit 0; fi
        if [[ ${UAVON_BATCH:-0} = 1 ]]; then exit 0; fi
        python3 "$cache/classify_metric.py" --base_root "$out/logs" | tee "$out/metrics.txt";;
    robot) out=$(cat "$cache/last"); start_robot;;
    raven) out=$(cat "$cache/last"); start_raven;;
    *) echo "usage: launch.sh {prepare|list|run|down|up|robot|raven}" >&2; exit 2;;
esac
