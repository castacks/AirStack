"""Connect raw RAVEN goals and MIGHTY trajectories to the camera-equipped Iris."""

import math
import time
from pathlib import Path

import numpy as np
import rclpy
import yaml
from airstack_msgs.msg import Odometry as TrackingPoint
from airstack_msgs.msg import TrajectoryXYZVYaw
from geometry_msgs.msg import Vector3
from nav_msgs.msg import Odometry
from nav_msgs.msg import Path as Plan
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py.point_cloud2 import read_points_numpy
from std_msgs.msg import Float64, String

from clearance import (
    damp_approach,
    limit_tracking,
    local_obstacles,
    near_returns,
    rotate_to_map,
)
from route import constrain, face_motion


class Adapter(Node):
    def __init__(self):
        super().__init__("uavon_route")
        path = Path("/out/mighty.yaml")
        cfg = yaml.safe_load(path.read_text())["/**"]["ros__parameters"]
        self.limits = cfg["z_min"], cfg["z_max"]
        self.rate = cfg["w_max"]
        self.heading = None
        self.position = None
        self.speed = cfg["v_max"]
        self.search = False
        self.staging = True
        self.correction = None
        self.create_subscription(Vector3, "/uavon/start_correction", self.correct, 1)
        self.obstacles = np.empty((0, 3))
        self.last_grid = self.last_depth = -math.inf
        self.near = np.empty((0, 3))
        self.create_subscription(
            PointCloud2, "sensors/front_stereo/points", self.depth, 1
        )
        self.last_reason = None
        self.create_subscription(
            String,
            "/uavon/phase",
            self.phase,
            5,
        )
        self.create_subscription(
            PointCloud2, "mighty/occupancy_grid", self.grid, qos_profile_sensor_data
        )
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

    def phase(self, msg):
        self.search = msg.data == "search"
        self.staging = False
        self.correction = None

    def correct(self, msg):
        if self.staging:
            self.correction = np.array([msg.x, msg.y, msg.z]), time.monotonic()

    def depth(self, msg):
        if self.position is None:
            return
        if msg.width:
            xyz = read_points_numpy(msg, field_names=["x", "y", "z"])
            self.near = near_returns(xyz, self.position, self.orientation)
        else:
            self.near = np.empty((0, 3))
        self.last_depth = time.monotonic()

    def grid(self, msg):
        if self.position is None or msg.header.frame_id.lstrip("/") != "map":
            return
        if msg.width:
            points = read_points_numpy(msg, field_names=["x", "y", "z"])
            self.obstacles = local_obstacles(points, self.position)
        else:
            self.obstacles = np.empty((0, 3))
        self.last_grid = time.monotonic()

    def track(self, msg):
        if self.correction is not None and self.position is not None:
            delta, stamp = self.correction
            if time.monotonic() - stamp < 0.35:
                p = msg.pose.position
                p.x, p.y, p.z = map(float, self.position + delta)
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
        if self.search and self.position is not None and not self.offset:
            p = msg.pose.position
            obstacles = np.concatenate((self.obstacles, self.near))
            xyz, yaw, reason = limit_tracking(
                self.position,
                np.array([p.x, p.y, p.z]),
                self.heading,
                obstacles,
                time.monotonic() - min(self.last_grid, self.last_depth) < 0.8,
                self.speed,
            )
            if reason != "stale":
                xyz, braking = damp_approach(
                    self.position, xyz, self.velocity, obstacles
                )
                if braking:
                    reason = "decelerate"
            p.x, p.y, p.z = map(float, xyz)
            q = msg.pose.orientation
            q.x = q.y = 0.0
            q.z, q.w = math.sin(yaw / 2), math.cos(yaw / 2)
            if reason != self.last_reason:
                self.get_logger().info(
                    f"Tracking {reason} nearby={len(self.obstacles)}"
                )
                self.last_reason = reason
        if self.look_at is not None:
            q = msg.pose.orientation
            half = self.look_at / 2
            q.x = q.y = 0.0
            q.z, q.w = math.sin(half), math.cos(half)
        self.tracking.publish(msg)

    def odom(self, msg):
        p = msg.pose.pose.position
        self.position = np.array([p.x, p.y, p.z])
        self.orientation = q = msg.pose.pose.orientation
        vel = msg.twist.twist.linear
        self.velocity = rotate_to_map(np.array([vel.x, vel.y, vel.z]), q)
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
