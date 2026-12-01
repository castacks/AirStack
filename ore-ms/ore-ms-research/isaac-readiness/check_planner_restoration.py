#!/usr/bin/env python3
"""Observe DROAN process stability, ROS wiring, and passive disparity outputs."""

import argparse
import json
from pathlib import Path
import time

MIN_SECONDS = 10.0


def process_identity(pid):
    try:
        directory = Path(f"/proc/{pid}")
        if (directory / "comm").read_text().strip() != "droan_gl_node":
            return None
        fields = (directory / "stat").read_text().rsplit(")", 1)[1].split()
        if fields[0] in {"Z", "X"}:
            return None
        return pid, int(fields[19])
    except (FileNotFoundError, ProcessLookupError):
        return None


def summarize(samples, streams, interfaces, duration):
    identity = samples[0] if samples else None
    stable = duration >= MIN_SECONDS and len(samples) >= 2 and identity is not None and all(
        sample == identity for sample in samples
    )
    functional = bool(streams) and all(
        len(messages) >= 3
        and all(b[0] > a[0] for a, b in zip(messages, messages[1:]))
        and messages[-1][1] >= duration - 2.0
        and messages[-1][1] - messages[0][1] >= MIN_SECONDS / 2
        for messages in streams.values()
    )
    return {
        "passed": stable and functional and bool(interfaces) and all(interfaces.values()),
        "duration_s": duration,
        "process_identity": identity,
        "process_samples": len(samples),
        "stable_process": stable,
        "interfaces": interfaces,
        "functional_output": functional,
        "outputs": {name: len(messages) for name, messages in streams.items()},
    }


def observe(pid, robot, seconds):
    import rclpy
    from rclpy.action.graph import get_action_server_names_and_types_by_node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Image

    namespace = f"/{robot}/droan"
    node_name = "disparity_expander_node"
    output_topics = [f"{namespace}/{side}_expanded" for side in ("foreground", "background")]
    rclpy.init()
    node = rclpy.create_node("ore_ms_planner_restoration_check")
    streams = {topic: [] for topic in output_topics}
    start = time.monotonic()

    def receive(topic, message):
        stamp = message.header.stamp.sec * 10**9 + message.header.stamp.nanosec
        if (stamp > 0 and message.header.frame_id and message.encoding == "32FC1"
                and message.width > 0 and message.height > 0
                and message.step >= message.width * 4
                and len(message.data) == message.height * message.step):
            streams[topic].append((stamp, time.monotonic() - start))

    try:
        for topic in output_topics:
            node.create_subscription(
                Image, topic, lambda msg, topic=topic: receive(topic, msg), qos_profile_sensor_data
            )
        samples = [process_identity(pid)]
        while time.monotonic() - start < seconds:
            rclpy.spin_once(node, timeout_sec=0.1)
            samples.append(process_identity(pid))
        duration = time.monotonic() - start
        interfaces = {}
        if (node_name, namespace) in node.get_node_names_and_namespaces():
            subscriptions = dict(node.get_subscriber_names_and_types_by_node(node_name, namespace))
            publishers = dict(node.get_publisher_names_and_types_by_node(node_name, namespace))
            actions = dict(get_action_server_names_and_types_by_node(node, node_name, namespace))
            interfaces = {
                "disparity_input": "stereo_msgs/msg/DisparityImage" in subscriptions.get(
                    f"/{robot}/perception/stereo_image_proc/disparity", []
                ),
                "camera_info_input": "sensor_msgs/msg/CameraInfo" in subscriptions.get(
                    f"/{robot}/sensors/front_stereo/right/camera_info", []
                ),
                "trajectory_output": "airstack_msgs/msg/TrajectoryXYZVYaw" in publishers.get(
                    f"/{robot}/trajectory_controller/trajectory_segment_to_add", []
                ),
                "navigate_action": "task_msgs/action/NavigateTask" in actions.get(
                    f"/{robot}/tasks/navigate", []
                ),
            }
            for topic in output_topics:
                infos = node.get_publishers_info_by_topic(topic)
                interfaces[topic] = len(infos) == 1 and (
                    infos[0].node_name, infos[0].node_namespace, infos[0].topic_type
                ) == (node_name, namespace, "sensor_msgs/msg/Image")
        return summarize(samples, streams, interfaces, duration)
    finally:
        node.destroy_node()
        rclpy.shutdown()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("pid", type=int, help="Planner PID in this process namespace")
    parser.add_argument("--robot", default="robot_1")
    parser.add_argument("--seconds", type=float, default=12)
    args = parser.parse_args()
    if not MIN_SECONDS <= args.seconds <= 60:
        parser.error("observation window must be 10 to 60 seconds")
    result = observe(args.pid, args.robot, args.seconds)
    print(json.dumps(result, indent=2))
    return 0 if result["passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
