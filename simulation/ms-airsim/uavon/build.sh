#!/bin/bash
set -eo pipefail
cd "$(dirname "$0")/../../.."
source .env
image="$PROJECT_DOCKER_REGISTRY/$PROJECT_NAME:v${VERSION}_robot-x86-64_${DOCKER_IMAGE_BUILD_MODE}"
git submodule update --init robot/ros_ws/src/global/world_models/vdb_mapping robot/ros_ws/src/global/world_models/vdb_mapping_ros2 common/ros_packages/gui/rviz/rviz_polygon_selection_tool
if [ ! -d modules/asm_mighty ]; then
    git clone -q --depth 1 -b v0.1.5 https://github.com/castacks/asm_mighty modules/asm_mighty
fi
test "$(git -C modules/asm_mighty rev-parse HEAD)" = 6049122e3a2b71cce9aba9788b8dbc5a5257a2ed
# The UAV-ON controller pauses for visibility. Keep this change local to
# this build and leave the pinned asm_mighty checkout pristine.
overlay=$(mktemp -d)
trap 'rm -rf -- "$overlay"' EXIT
src=mighty/src/mighty/mighty.cpp
mkdir -p "$overlay/$(dirname "$src")"
cp "modules/asm_mighty/$src" "$overlay/$src"
git -C "$overlay" apply --no-index "$PWD/simulation/ms-airsim/uavon/mighty-tracking.patch"
docker run --rm -v "$overlay/$src:/root/AirStack/robot/ros_ws/src/modules/asm_mighty/$src:ro" -v "$PWD/modules/asm_mighty:/root/AirStack/robot/ros_ws/src/modules/asm_mighty" -v "$PWD:/root/AirStack" -v "$PWD/common/ros_packages:/root/AirStack/robot/ros_ws/src/common" \
  -w /root/AirStack/robot/ros_ws --entrypoint bash "$image" -ec '
    source /opt/ros/jazzy/setup.bash
    export CMAKE_BUILD_PARALLEL_LEVEL=3 MAKEFLAGS=-j3
    colcon build --symlink-install --parallel-workers 4 --packages-up-to autonomy_bringup robot_descriptions interface_bringup mavros_interface robot_interface drone_safety_monitor takeoff_landing_planner trajectory_controller mighty mighty_bridge global_mapper_ros pid_controller
  '
