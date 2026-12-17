"""Record only flight/evaluation signals and a single multi-query voxel cloud."""

from pathlib import Path
import json
import os
import signal
import sys

CLOUD = "/rayfronts/msg_serv/voxels_sim/all"
LABELS = "/uavon/voxel_labels"
PLAN = "/robot_1/global_plan"
ODOM = "/robot_1/odometry_conversion/odometry"
SCORES = "/uavon/scores"
TOPICS = (
    CLOUD,
    LABELS,
    PLAN,
    ODOM,
    SCORES,
    "/input_prompt",
    "/lvlm_output",
    "/tf",
    "/tf_static",
    "/gcs/annotations/bboxes",
    "/gcs/robot_markers",
    "/uavon/phase",
    "/filtered_rays",
    "/filtered_voxel_bbox",
    "/robot_1/trajectory_controller/trajectory_override",
    "/rayfronts/pose/img",
    "/rayfronts/pose/img_depth",
)


def verify(folder):
    import rosbag2_py as bag
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import PointCloud2
    from std_msgs.msg import String

    metadata = bag.Info().read_metadata(str(folder), "mcap")
    counts = {
        t.topic_metadata.name: t.message_count
        for t in metadata.topics_with_message_count
    }
    required = (ODOM, SCORES, LABELS, CLOUD, PLAN, "/input_prompt")
    if any(not counts.get(t) for t in required) or set(counts).difference(TOPICS):
        raise ValueError(f"Unexpected bag inventory {counts}")
    reader = bag.SequentialReader()
    reader.open(
        bag.StorageOptions(uri=str(folder), storage_id="mcap"),
        bag.ConverterOptions("", ""),
    )
    reader.set_filter(bag.StorageFilter(topics=[LABELS, CLOUD]))
    widths, label_sets, clouds = set(), set(), 0
    while reader.has_next():
        topic, raw, _ = reader.read_next()
        if topic == LABELS:
            names = json.loads(deserialize_message(raw, String).data)
            label_sets.add(tuple(names))
        else:
            msg = deserialize_message(raw, PointCloud2)
            fields = [field.name for field in msg.fields]
            width = len(fields) - 3
            expected = ["x", "y", "z"] + [f"sim_{i}" for i in range(width)]
            if not msg.width or width < 1 or fields != expected:
                raise ValueError(f"Malformed voxel fields {fields}")
            widths.add(width)
            clouds += 1
    if not clouds or not widths.issubset({len(v) for v in label_sets}):
        raise ValueError("Missing query labels for voxel cloud")
    print(
        json.dumps(dict(messages=counts, clouds=clouds, label_sets=sorted(label_sets)))
    )


if __name__ == "__main__":
    folder = Path("/out/bag")
    if sys.argv[1] == "record":
        signal.signal(signal.SIGINT, signal.SIG_DFL)
        Path("/out/bag.pid").write_text(str(os.getpid()))
        os.execvp(
            "ros2",
            [
                "ros2",
                "bag",
                "record",
                "-s",
                "mcap",
                "--storage-preset-profile",
                "zstd_fast",
                "--node-name",
                "uavon_recorder",
                "--disable-keyboard-controls",
                "-o",
                str(folder),
                "--topics",
                *TOPICS,
            ],
        )
    else:
        verify(folder)
