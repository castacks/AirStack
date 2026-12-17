"""Connect raw RAVEN goals and MIGHTY trajectories to the camera-equipped Iris."""

import math
from pathlib import Path

import rclpy
import yaml
from airstack_msgs.msg import Odometry as TrackingPoint
from airstack_msgs.msg import TrajectoryXYZVYaw
from ament_index_python.packages import get_package_share_directory
from nav_msgs.msg import Odometry
from nav_msgs.msg import Path as Plan
from rclpy.node import Node
from route import constrain, face_motion
from std_msgs.msg import Float64


class Adapter(Node):
    def __init__(self):
        super().__init__("uavon_route")
        path = (
            Path(get_package_share_directory("mighty_bridge"))
            / "config/mighty_airstack.yaml"
        )
        cfg = yaml.safe_load(path.read_text())["/**"]["ros__parameters"]
        self.limits = cfg["z_min"], cfg["z_max"]
        self.rate = cfg["w_max"]
        self.heading = None
        self.look_at = None
        self.create_subscription(
            Float64, "/uavon/direct_yaw", lambda m: setattr(self, "look_at", m.data), 1
        )
        self.offset = 0.0
        self.anchor = None
        self.tracking = self.create_publisher(TrackingPoint, "uavon/tracking_point", 1)
        self.create_subscription(
            TrackingPoint, "trajectory_controller/tracking_point", self.track, 1
        )
        self.create_subscription(
            Float64, "/uavon/scan_offset", lambda m: setattr(self, "offset", m.data), 1
        )
        self.plan = self.create_publisher(Plan, "uavon/bounded_plan", 1)
        self.flight = self.create_publisher(
            TrajectoryXYZVYaw, "trajectory_controller/trajectory_override", 1
        )
        self.create_subscription(Plan, "global_plan", self.bound, 1)
        self.create_subscription(Odometry, "odometry_conversion/odometry", self.odom, 1)
        self.create_subscription(
            TrajectoryXYZVYaw, "uavon/mighty_trajectory", self.forward, 1
        )

    def track(self, msg):
        # ROBOT_POSE tracks the latest pose. Freeze the original position
        # and heading throughout the scan to avoid positive yaw feedback.
        if self.offset and self.heading is not None:
            if self.anchor is None:
                self.anchor = (msg.pose.position, self.heading)
            msg.pose.position, start = self.anchor
            half = (start + self.offset) * 0.5
            q = msg.pose.orientation
            q.x = q.y = 0.0
            q.z, q.w = math.sin(half), math.cos(half)
        else:
            self.anchor = None
        if self.look_at is not None:
            q = msg.pose.orientation
            half = self.look_at / 2
            q.x = q.y = 0.0
            q.z, q.w = math.sin(half), math.cos(half)
        self.tracking.publish(msg)

    def odom(self, msg):
        q = msg.pose.pose.orientation
        self.heading = math.atan2(
            2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)
        )

    def bound(self, msg):
        if msg.header.frame_id == "map" and constrain(
            [pose.pose.position for pose in msg.poses], *self.limits
        ):
            self.plan.publish(msg)
        else:
            self.get_logger().warn("Ignoring empty, invalid or non-map route")

    def forward(self, msg):
        if (
            self.heading is not None
            and len(msg.waypoints) > 1
            and all(abs(p.yaw) < 1e-6 for p in msg.waypoints)
        ):
            face_motion(msg.waypoints, self.heading, self.rate)
        self.flight.publish(msg)


rclpy.init()
rclpy.spin(Adapter())
