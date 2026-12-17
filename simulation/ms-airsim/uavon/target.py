"""Foxglove-only ground truth. UAV-ON supplies object centers, not 3D boxes."""

import json
from pathlib import Path

import rclpy
from geometry_msgs.msg import Point
from rclpy.node import Node
from std_msgs.msg import ColorRGBA
from visualization_msgs.msg import Marker, MarkerArray


def markers(task, origin):
    result = []
    for i, (north, east, down) in enumerate(task["pose"]):
        x, y, z = east - origin[1], north - origin[0], origin[2] - down
        for j, kind in enumerate((Marker.ARROW, Marker.TEXT_VIEW_FACING)):
            m = Marker(ns="uavon_ground_truth", id=2 * i + j, type=kind)
            m.header.frame_id = "map"
            m.pose.orientation.w = 1.0
            m.color = ColorRGBA(r=1.0, g=0.03, b=0.62, a=1.0)
            if kind == Marker.ARROW:
                m.points = [Point(x=x, y=y, z=z + 9.0), Point(x=x, y=y, z=z)]
                m.scale.x, m.scale.y, m.scale.z = 0.35, 1.6, 2.5
            else:
                m.pose.position = Point(x=x, y=y, z=z + 10.5)
                m.text = "GT • " + task["query"]
                m.scale.z = 1.5
            result.append(m)
    return MarkerArray(markers=result)


if __name__ == "__main__":
    rclpy.init()
    node = Node("uavon_truth_display")
    pub = node.create_publisher(MarkerArray, "/uavon/ground_truth", 1)
    gcs = node.create_publisher(MarkerArray, "/gcs/annotations/bboxes", 1)
    msg = markers(
        json.loads(Path("/out/episode.json").read_text()),
        json.loads(Path("/out/launch_ned.json").read_text()),
    )
    node.create_timer(1.0, lambda: gcs.publish(msg))
    node.create_timer(1.0, lambda: pub.publish(msg))
    rclpy.spin(node)
