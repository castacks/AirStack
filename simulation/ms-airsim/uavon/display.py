"""Iris, tracked path and controller trajectory for Foxglove."""

import math

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import ColorRGBA
from visualization_msgs.msg import Marker, MarkerArray


def marker(ns, kind, size, frame="map"):
    obj = Marker(ns=ns, type=kind)
    obj.header.frame_id = frame
    obj.pose.orientation.w = 1.0
    obj.scale.x = obj.scale.y = obj.scale.z = size
    obj.color = ColorRGBA(r=1.0, g=1.0, b=1.0, a=1.0)
    return obj


class Display(Node):
    def __init__(self):
        super().__init__("iris_display")
        self.pub = self.create_publisher(MarkerArray, "/gcs/robot_markers", 5)
        self.mesh = marker("robot_meshes", Marker.MESH_RESOURCE, 1.0, "base_link")
        self.mesh.frame_locked = True
        self.mesh.mesh_use_embedded_materials = True
        self.mesh.mesh_resource = "package://uavon_iris/iris.glb"
        self.path = marker("robot_1_traj", Marker.LINE_STRIP, 0.085)
        self.path.color = ColorRGBA(r=1.0, g=0.55, b=0.08, a=1.0)
        self.plans = []
        self.cloud = None
        self.rgb = self.create_publisher(
            PointCloud2, "/gcs/payload/robot_1/rgb_voxels", 1
        )
        self.create_subscription(
            Odometry, "/robot_1/odometry_conversion/odometry", self.track, 1
        )
        self.create_subscription(
            MarkerArray, "/robot_1/trajectory_controller/trajectory_vis", self.plan, 1
        )
        self.create_subscription(PointCloud2, "/rayfronts/voxel_rgb", self.update, 1)
        self.create_timer(0.25, self.publish)
        self.create_timer(1.0, self.voxels)

    def track(self, msg):
        p = msg.pose.pose.position
        points = self.path.points
        if points:
            last = points[-1]
            if math.dist((last.x, last.y, last.z), (p.x, p.y, p.z)) < 0.1:
                return
        points.append(p)

    def plan(self, msg):
        self.plans = []
        for obj in msg.markers:
            if (
                obj.type in (Marker.LINE_STRIP, Marker.LINE_LIST)
                and obj.action == Marker.ADD
            ):
                obj.ns = "robot_1_traj"
                obj.id = 1 + len(self.plans)
                obj.colors = []
                obj.color = ColorRGBA(r=0.05, g=0.93, b=1.0, a=1.0)
                obj.scale.x = 0.11
                if len(obj.points) < 2:
                    obj.action = Marker.DELETE
                self.plans.append(obj)

    def publish(self):
        markers = [self.mesh]
        if len(self.path.points) >= 2:
            markers.append(self.path)
        self.pub.publish(MarkerArray(markers=markers + self.plans))

    def update(self, msg):
        self.cloud = msg

    def voxels(self):
        # Forward the native cloud to the existing AirStack Foxglove layout.
        if self.cloud is not None and self.rgb.get_subscription_count():
            self.rgb.publish(self.cloud)


rclpy.init()
rclpy.spin(Display())
