"""Place the map origin at the settled launch position without changing MAVROS attitudes or velocities."""

from collections import deque
from statistics import median

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data


class Origin(Node):
    def __init__(self):
        super().__init__("launch_origin")
        self.offset = None
        self.samples = deque(maxlen=100)
        self.pub = self.create_publisher(Odometry, "uavon/local_odom", 5)
        self.create_subscription(
            Odometry,
            "interface/mavros/local_position/odom",
            self.publish_relative,
            qos_profile_sensor_data,
        )

    def publish_relative(self, msg):
        p = msg.pose.pose.position
        if self.offset is None:
            self.samples.append((p.x, p.y, p.z))
            if len(self.samples) < self.samples.maxlen or any(
                max(a) - min(a) > 0.15 for a in zip(*self.samples)
            ):
                return
            self.offset = tuple(map(median, zip(*self.samples)))
            self.get_logger().info(f"MAVROS launch origin {self.offset}")
        p.x -= self.offset[0]
        p.y -= self.offset[1]
        p.z -= self.offset[2]
        self.pub.publish(msg)


rclpy.init()
rclpy.spin(Origin())
