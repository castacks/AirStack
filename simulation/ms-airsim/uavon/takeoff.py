"""Command a simulated AirStack takeoff to an episode's NED altitude."""

import math
import sys
import time

import rclpy
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.node import Node
from task_msgs.action import TakeoffTask

rclpy.init(args=[])
node = Node("uavon_takeoff", namespace="robot_1")
client = ActionClient(node, TakeoffTask, "tasks/takeoff")
if not client.wait_for_server(timeout_sec=65):
    raise TimeoutError("AirStack takeoff unavailable")
samples = []
node.create_subscription(
    Odometry,
    "odometry_conversion/odometry",
    lambda m: samples.append(m.pose.pose.position.z),
    10,
)
deadline = time.monotonic() + 90
while len(samples) < 80 or max(samples[-80:]) - min(samples[-80:]) > 0.15:
    rclpy.spin_once(node, timeout_sec=0.2)
    if time.monotonic() > deadline:
        raise TimeoutError("Odometry failed to settle")
climb = float(sys.argv[1])
if not math.isfinite(climb) or climb <= 0:
    raise ValueError(f"Invalid climb {climb}")
target = samples[-1] + climb
print("Ground map Z", samples[-1], "climb", climb, "target map Z", target, flush=True)
goal = TakeoffTask.Goal(target_altitude_m=target, velocity_m_s=1.0)
f = client.send_goal_async(goal)
rclpy.spin_until_future_complete(node, f, timeout_sec=8)
if not f.done() or not f.result().accepted:
    raise RuntimeError("Takeoff goal rejected")
result = f.result().get_result_async()
rclpy.spin_until_future_complete(node, result, timeout_sec=90 + climb * 3)
if not result.done() or not result.result().result.success:
    raise RuntimeError(
        str(result.result().result) if result.done() else "Takeoff timed out"
    )
print("Takeoff complete", samples[-1], flush=True)
