"""Unscored simulator diagnostic using the annotated start and target location."""

import json
import math
import time

import rclpy
from evaluate import Evaluator, client, root, state, task, wait_hover
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path
from std_msgs.msg import Float64, String


def approach():
    node = Evaluator()
    yaw_cmd = node.create_publisher(Float64, "/uavon/direct_yaw", 1)
    route = node.create_publisher(Path, "/robot_1/global_plan", 1)
    deadline = time.monotonic() + 60
    while not (
        node.ready()
        and route.get_subscription_count()
        and yaw_cmd.get_subscription_count()
    ):
        rclpy.spin_once(node, timeout_sec=0.2)
        if time.monotonic() > deadline:
            raise TimeoutError("Waiting for diagnostic topics")
    pos, yaw = wait_hover()
    origin = json.loads((root / "launch_ned.json").read_text())
    target = min(task["pose"], key=lambda p: math.dist(p, pos))

    def local(p):
        return p[1] - origin[1], p[0] - origin[0], origin[2] - p[2]

    tx, ty, tz = local(target)
    x, y, z = local(pos)
    angle = math.atan2(ty - y, tx - x)
    goal = (tx - 8 * math.cos(angle), ty - 8 * math.sin(angle), max(3.5, tz + 4.0))
    plan = Path()
    plan.header.frame_id = "map"
    for i in range(21):
        p = PoseStamped()
        p.header.frame_id = "map"
        p.pose.orientation.w = math.cos(angle / 2)
        p.pose.orientation.z = math.sin(angle / 2)
        p.pose.position.x, p.pose.position.y, p.pose.position.z = [
            a + (b - a) * i / 20 for a, b in zip((x, y, z), goal)
        ]
        plan.poses.append(p)
    print("Diagnostic only. Target", (tx, ty, tz), "observation point", goal)
    node.phase.publish(String(data="direct"))
    node.prompt.publish(String(data=task["query"]))
    baseline = client.simGetCollisionInfo("robot_1").time_stamp
    heading = math.pi / 2 - yaw
    started = last = time.monotonic()
    report = sent = 0
    while rclpy.ok():
        rclpy.spin_once(node, timeout_sec=0.05)
        now = time.monotonic()
        pos, yaw = state()
        xyz = local(pos)
        wanted = math.atan2(ty - xyz[1], tx - xyz[0])
        limit = min(0.1, now - last) * 0.65
        last = now
        heading += max(-limit, min(limit, math.remainder(wanted - heading, math.tau)))
        yaw_cmd.publish(Float64(data=heading))
        hit = client.simGetCollisionInfo("robot_1")
        if hit.has_collided and hit.time_stamp > baseline:
            raise RuntimeError(f"Collision with {hit.object_name}")
        if now - report > 1:
            report = now
            print(
                "map",
                [round(v, 2) for v in xyz],
                "range",
                round(math.dist(pos, target), 2),
                "goal error",
                round(math.dist(xyz, goal), 2),
                "frames",
                node.steps,
            )
        if now - started > 6 and node.cells and now - sent > 1:
            plan.header.stamp = node.get_clock().now().to_msg()
            route.publish(plan)
            sent = now


if __name__ == "__main__":
    rclpy.init()
    approach()
