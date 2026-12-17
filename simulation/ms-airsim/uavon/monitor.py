"""Console telemetry for the live AirStack graph."""

import json
import math
import time
from collections import Counter

import rclpy
from airstack_msgs.msg import TrajectoryXYZVYaw
from nav_msgs.msg import Odometry, Path
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Int64, String
from tuning import MIN_CLUSTER


class Monitor(Node):
    def __init__(self):
        super().__init__("uavon_monitor", namespace="robot_1")
        self.count = Counter()
        self.phase = "setup"
        self.mode = "waiting"
        self.goal = "-"
        self.speed = self.cells = self.length = 0
        self.pos = None

        def sub(kind, topic, callback):
            self.create_subscription(
                kind,
                topic,
                callback,
                qos_profile_sensor_data if topic == "mighty/occupancy_grid" else 5,
            )

        sub(String, "/input_prompt", lambda m: print("QUERY  " + m.data))
        sub(String, "/lvlm_output", lambda m: print("LVLM   " + m.data))
        sub(String, "/uavon/phase", self.status)
        sub(String, "/uavon/behavior", self.behavior)
        sub(String, "/uavon/scores", self.scores)
        sub(Int64, "/uavon/active_voxels", lambda m: setattr(self, "cells", m.data))
        sub(Odometry, "odometry_conversion/odometry", self.odom)
        sub(Path, "uavon/bounded_plan", self.plan)
        sub(
            TrajectoryXYZVYaw,
            "uavon/mighty_trajectory",
            lambda m: self.count.update(["overrides"]),
        )
        sub(
            PointCloud2,
            "sensors/front_stereo/points",
            lambda m: self.count.update(["depth"]),
        )
        sub(PointCloud2, "mighty/occupancy_grid", lambda m: self.count.update(["grid"]))
        sub(PointCloud2, "/rayfronts/voxel_rgb", lambda m: self.count.update(["rgb"]))
        self.create_timer(2.0, self.report)

    def scores(self, msg):
        sample = json.loads(msg.data)
        with open("/out/live.log", "a") as log:
            if "detail" in sample:
                d = sample["detail"]
                name = next(iter(sample["queries"]))
                print(
                    f"Direct   {name}   {time.strftime('%T')}   softmax      cosine at peak    above threshold",
                    file=log,
                )
                for key, kind in [("vox_sim", "voxels"), ("ray_sim", "rays")]:
                    if key not in d:
                        print(f"  {kind}   waiting for data", file=log)
                        continue
                    info = d[key]
                    other = max((v, k) for k, v in info["labels"].items() if k != name)
                    cluster = (
                        f"   largest cluster {info['cluster']}/{MIN_CLUSTER}"
                        if key == "vox_sim"
                        else ""
                    )
                    print(
                        f"  {kind:6}              {info['peak']:.5f}      {info['cosine']:.4f}           {info['above']}/{info['total']}{cluster}",
                        file=log,
                    )
                    print(
                        f"          strongest alternative at peak   {other[1]} {other[0]:.4f}",
                        file=log,
                    )
                return
            for label, pair in sample["queries"].items():
                voxel, ray = ("--" if x is None else f"{x:.4f}" for x in pair)
                count = sample.get("clusters", {}).get(label, "--")
                print(
                    f"{sample['mode']:16}  {label}    voxel max {voxel}    ray max {ray}    cluster {count}/{MIN_CLUSTER}",
                    file=log,
                )

    def status(self, m):
        self.phase = m.data
        if self.phase == "finished":
            print("FINISHED  holding position")
        if self.phase == "scan":
            self.length = 0
            self.count.clear()

    def behavior(self, m):
        self.count.update(["score updates"])
        if m.data != self.mode:
            self.mode = m.data
            print("MODE   " + self.mode)

    def plan(self, m):
        if m.poses:
            self.count.update(["plans"])
            p = m.poses[-1].pose.position
            self.goal = f"({p.x:.1f}, {p.y:.1f}, {p.z:.1f})"

    def odom(self, m):
        v = m.twist.twist.linear
        self.speed = math.hypot(v.x, v.y, v.z)
        p = m.pose.pose.position
        if self.pos and self.phase in ("scan", "search"):
            self.length += math.dist(self.pos, (p.x, p.y, p.z))
        self.pos = (p.x, p.y, p.z)

    def report(self):
        if self.phase == "finished":
            return
        if self.pos is None:
            print("Waiting for settled odometry")
            return
        print(
            f"{time.strftime('%T')}  {self.phase:9s} {self.mode:15s}  speed {self.speed:.2f} m/s  map z {self.pos[2]:.2f} m  cells {self.cells:,}"
        )
        if self.phase == "search":
            print(
                f"  score updates {self.count['score updates']}   odom travel {self.length:.1f} m"
            )
        print(
            f"  goal {self.goal}   plans {self.count['plans']}   MIGHTY overrides {self.count['overrides']}   clouds {self.count['depth']}   grids {self.count['grid']} rgb maps {self.count['rgb']}"
        )


rclpy.init()
rclpy.spin(Monitor())
