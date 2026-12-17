"""Feed MIGHTY optical-frame XYZ points from the same planar depth as RayFronts."""

import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, Image, PointCloud2
from sensor_msgs_py.point_cloud2 import create_cloud_xyz32


class Cloud(Node):
    def __init__(self):
        super().__init__("depth_points")
        self.info = None
        prefix = "sensors/front_stereo/"
        self.pub = self.create_publisher(PointCloud2, prefix + "points", 1)
        self.create_subscription(
            CameraInfo, prefix + "left/camera_info", self.calibrate, 1
        )
        self.create_subscription(
            Image, prefix + "left/depth_ground_truth", self.project, 1
        )

    def calibrate(self, info):
        if self.info is None or self.info.k.tolist() != info.k.tolist():
            v, u = np.mgrid[: info.height : 4, : info.width : 4]
            self.rays = np.stack(
                (
                    (u - info.k[2]) / info.k[0],
                    (v - info.k[5]) / info.k[4],
                    np.ones_like(u),
                ),
                axis=-1,
            ).astype(np.float32)
            self.info = info

    def project(self, msg):
        if self.info is None:
            return
        if msg.encoding != "32FC1" or (msg.width, msg.height) != (
            self.info.width,
            self.info.height,
        ):
            raise ValueError("Expected AirSim planar depth matching camera_info")
        z = np.frombuffer(msg.data, dtype="<f4").reshape(msg.height, msg.step // 4)[
            ::4, : msg.width : 4
        ]
        valid = (z > 0.3) & (z < 30.0)
        xyz = self.rays[valid] * z[valid, None]
        self.pub.publish(create_cloud_xyz32(msg.header, xyz))


rclpy.init()
rclpy.spin(Cloud())
