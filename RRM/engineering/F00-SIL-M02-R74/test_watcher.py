"""Exercise the R74 ROS adapter using synthetic endpoints on a private fixture domain."""
import json
import os
from time import monotonic

import rclpy
from airstack_msgs.srv import TrajectoryMode
from mavros_msgs.msg import ExtendedState, State
from nav_msgs.msg import Odometry
from rosgraph_msgs.msg import Clock
from std_msgs.msg import Bool, String

from interlock import Watcher


def main():
    assert os.environ.get("ROS_DOMAIN_ID") == "230"
    rclpy.init(args=[])
    namespace = "/robot_1/behavior/drone_safety_monitor"
    node = rclpy.create_node("drone_safety_monitor", namespace=namespace)
    signals = (
        (String, namespace + "/state_health_reason"),
        (Bool, namespace + "/pause_escalation_required"),
        (Clock, "/clock"),
        (Odometry, "/robot_1/odometry_conversion/odometry"),
        (State, "/robot_1/interface/mavros/state"),
        (ExtendedState, "/robot_1/interface/mavros/extended_state"),
    )
    publishers = [node.create_publisher(kind, topic, 1) for kind, topic in signals]
    pins = {
        name: bytes(node.get_publishers_info_by_topic(topic)[0].endpoint_gid).hex()
        for name, (_, topic) in zip(("monitor", "escalation"), signals[:2])
    }
    node.create_service(TrajectoryMode, "/robot_1/trajectory_controller/set_trajectory_mode",
                        lambda request, response: response)
    os.environ.update(
        RRM_R74_MONITOR_GIDS=json.dumps(pins), RRM_R74_STARTUP_S="2.5",
        RRM_R74_FRESHNESS_S="1.5", RRM_R74_DURATION_S="4",
    )
    watcher = Watcher()
    try:
        assert watcher.watch.state == "PRE_OPERATIONAL"
        start = monotonic()
        seq = 0
        while monotonic() - start < 2:
            seq += 1
            messages = [String(data="healthy"), Bool(data=False), Clock(), Odometry(),
                        State(connected=True), ExtendedState(landed_state=1)]
            messages[2].clock.sec = seq
            messages[3].header.stamp.sec = seq
            for publisher, message in zip(publishers, messages):
                publisher.publish(message)
            rclpy.spin_once(node, timeout_sec=0.02)
            if watcher.sample() == "HEALTH_OBSERVED":
                break
        assert watcher.watch.state == "HEALTH_OBSERVED", watcher.watch.reason
        publishers[1].publish(Bool(data=True))
        until = monotonic() + 0.5
        while watcher.sample() != "STOP_REQUIRED" and monotonic() < until:
            rclpy.spin_once(node, timeout_sec=0.02)
        assert watcher.watch.reason == "unsafe_or_lost_escalation", watcher.watch.reason
        print("actual adapter: bound monitor GIDs, typed trajectory discovery, health, escalation latch")
    finally:
        watcher.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
