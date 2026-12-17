#!/bin/bash
set -eo pipefail
source /opt/ros/jazzy/setup.bash
source /root/AirStack/robot/ros_ws/install/setup.bash
cd /root/AirStack/simulation/ms-airsim/uavon
case "$1" in
    takeoff) python3 -u takeoff.py "$2";;
    mode) ros2 service call /robot_1/trajectory_controller/set_trajectory_mode airstack_msgs/srv/TrajectoryMode "{mode: $2}";;
esac
