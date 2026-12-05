#!/bin/bash
# Entrypoint for the two held candidate containers. Explicit modes are manual.
set -eo pipefail

cd /tmp
test "${AUTOLAUNCH:-}" = false
test "${ROBOT_NAME:-}" = robot_1
test "${ROS_DOMAIN_ID:-}" = 1
workspace=/root/AirStack/robot/ros_ws/install
overlay=/rrm-m04a/install/interface_bringup
launch=/root/AirStack/stacks/full_default/launch

sha256sum --strict --check <<SUMS
5badb2bb1c660e64012d88e09f695181e8ec7132fee91b9bdd9e85a7d34e52ab  $workspace/robot_interface/lib/robot_interface/robot_interface_node
5173ece556bed1d09911c17c690f3702d42d4bcb1b95c9322a8d8d01e45e667b  $workspace/mavros_interface/lib/libmavros_interface.so
f9169b41f3759561205ca3443f9defbe5ee55203cc2e2aa71968e4f3e5c52c94  /opt/ros/jazzy/lib/mavros/mavros_node
bafc67746caaa7e549f6af3d739851965118d12d29fec377ecef9c0154c60ff6  $overlay/lib/interface_bringup/wait_for_mavros.py
d981e3e6f917c5be7a578081feca3f3da4a4e697ed3162ec262a7b815520f5fc  $overlay/share/interface_bringup/launch/interface.launch.py
3fa1070b37d7fb684142457ad5429b6953418a76a3015350845945e7b7176efe  $launch/f00_m04b.launch.xml
7efd4ac0a88ae9e19b5e8caa0841056adde0c1896aa28a5797f9f1e72de2f031  $launch/stack.launch.xml
SUMS
test -x "$overlay/lib/interface_bringup/wait_for_mavros.py"
test -x "$workspace/robot_interface/lib/robot_interface/robot_interface_node"
test -x "$workspace/drone_safety_monitor/lib/drone_safety_monitor/drone_safety_monitor"
test -f "$workspace/mavros_interface/share/ament_index/resource_index/robot_interface__pluginlib__plugin/mavros_interface"

source /opt/ros/jazzy/setup.bash
source /opt/airstack/stereo_image_proc/local_setup.bash
source "$workspace/local_setup.bash"
for package in desktop_bringup autonomy_bringup interface_bringup robot_interface mavros_interface drone_safety_monitor; do
    test "$(ros2 pkg prefix "$package")" = "$workspace/$package"
done
test "$(ros2 pkg prefix mavros)" = /opt/ros/jazzy

case "${RRM_R72_ROLE:-}" in
    robot)
        test "${FCU_URL:-}" = udp://172.31.0.201:14541@172.31.0.200:14581
        test "${TGT_SYSTEM:-}" = 2
        test "${AIRSTACK_STACK_DIR:-}" = /root/AirStack/stacks/full_default
        test "${AIRSTACK_STACK_ENTRY:-}" = f00_m04b
        test "${RECORD_BAGS:-}" = false
        test "${DEBUG_RVIZ:-}" = false
        source /rrm-m04a/install/local_setup.bash
        test "$(ros2 pkg prefix interface_bringup)" = "$overlay"
        ;;
    monitor) ;;
    *) exit 2 ;;
esac

case "${1:-}" in
    check) printf 'R72 %s candidate paths verified\n' "$RRM_R72_ROLE" ;;
    hold) exec /bin/sleep infinity ;;
    robot)
        test "$RRM_R72_ROLE" = robot
        exec ros2 launch desktop_bringup robot.launch.xml sim:=true
        ;;
    monitor)
        test "$RRM_R72_ROLE" = monitor
        exec ros2 launch /rrm/r72/monitor.launch.xml
        ;;
    *) exit 2 ;;
esac
