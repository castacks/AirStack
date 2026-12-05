#!/usr/bin/env bash
set -euo pipefail

if [[ $# != 2 || ${1:-} != /* || ! ${2:-} =~ ^sha256:[0-9a-f]{64}$ ]]; then
    echo "Usage: bash stage_overlay.sh /absolute/new/staging-directory sha256:<local-robot-image-id>" >&2
    exit 2
fi

repo=$(git -C "$(dirname "$0")" rev-parse --show-toplevel)
stage=$1
image=$2
package=RRM/engineering/F00-STARTUP-M04A/development/robot/ros_ws/src/interface/interface_bringup
wrapper=RRM/engineering/F00-STARTUP-M04B-0/proposal/stacks/full_default/launch/f00_m04b.launch.xml
docker image inspect "$image" >/dev/null
(
    cd "$repo"
    awk -v package="$package/" 'index($2, package) == 1' RRM/evidence/F00-STARTUP-M04A/SHA256SUMS |
        sha256sum --strict --check -
)
mkdir -- "$stage"
cp -a -- "$repo/stacks" "$stage/stacks"
install -m 0644 -- "$repo/$wrapper" "$stage/stacks/full_default/launch/f00_m04b.launch.xml"

docker run --rm --pull=never --network=none --cap-drop=ALL \
    --security-opt=no-new-privileges --entrypoint /bin/bash \
    --mount "type=bind,source=$repo/$package,target=/rrm-m04a-source,readonly" \
    --mount "type=bind,source=$stage,target=/rrm-m04a" \
    "$image" --noprofile --norc -c '
        set -eo pipefail
        source /opt/ros/jazzy/setup.bash
        python3 -B -c "import rclpy, launch, launch_ros, ament_index_python; from mavros_msgs.msg import State, ExtendedState; from rcl_interfaces.srv import GetParameters, SetParameters"
        cd /rrm-m04a
        colcon --log-base log build --base-paths /rrm-m04a-source \
            --packages-select interface_bringup --build-base build --install-base install \
            --executor sequential --cmake-args -DBUILD_TESTING=OFF
        source install/local_setup.bash
        prefix=/rrm-m04a/install/interface_bringup
        test "$(ros2 pkg prefix interface_bringup)" = "$prefix"
        test -x "$prefix/lib/interface_bringup/wait_for_mavros.py"
        cmp /rrm-m04a-source/scripts/wait_for_mavros.py "$prefix/lib/interface_bringup/wait_for_mavros.py"
        cmp /rrm-m04a-source/launch/interface.launch.py "$prefix/share/interface_bringup/launch/interface.launch.py"
    '
