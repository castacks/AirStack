"""Evaluate a dual-budget continuous flight in AirSim world NED coordinates."""

import json
import math
import time
from pathlib import Path

import airsim
import rclpy
from geometry_msgs.msg import Vector3
from nav_msgs.msg import Path as Plan
from rclpy.node import Node
from std_msgs.msg import Float64, Int64, String

from route import scan_complete, scan_reference, start_correction, yaw_change
from score import budget_reached, distance, save

root = Path("/out")
task = json.loads((root / "episode.json").read_text())
start = task["start_pose"]["start_position"]
client = airsim.MultirotorClient(timeout_value=5)


def state():
    pose = client.simGetObjectPose("robot_1")
    p = pose.position
    return [p.x_val, p.y_val, p.z_val], airsim.to_eularian_angles(pose.orientation)[2]


def wait_hover(correction=None):
    count = 0
    deadline = time.monotonic() + 35
    while time.monotonic() < deadline:
        pos, yaw = state()
        if correction is not None:
            dx, dy, dz = start_correction(pos, start)
            correction.publish(Vector3(x=dx, y=dy, z=dz))
        velocity = client.simGetGroundTruthKinematics("robot_1").linear_velocity
        speed = math.hypot(velocity.x_val, velocity.y_val, velocity.z_val)
        count = count + 1 if math.dist(pos, start) < 0.75 and speed < 0.35 else 0
        if count >= 10:
            print("Verified hover", pos, "error", math.dist(pos, start), flush=True)
            return pos, yaw
        time.sleep(0.1)
    raise RuntimeError(f"Unstable or wrong start: measured {pos}, expected {start}")


class Evaluator(Node):
    def __init__(self):
        super().__init__("uavon_evaluator")
        self.correction = self.create_publisher(Vector3, "/uavon/start_correction", 1)
        self.prompt = self.create_publisher(String, "/input_prompt", 5)
        self.phase = self.create_publisher(String, "/uavon/phase", 5)
        self.offset = self.create_publisher(Float64, "/uavon/scan_offset", 1)
        self.steps = self.plans = self.cells = 0
        self.stopped = False
        self.mode = "Mapping 360"
        self.create_subscription(String, "/uavon/scores", self.decision, 10)
        self.create_subscription(
            Int64, "/uavon/active_voxels", lambda m: setattr(self, "cells", m.data), 10
        )
        self.create_subscription(Plan, "/robot_1/global_plan", self.plan, 10)

    def plan(self, msg):
        if msg.poses:
            self.plans += 1

    def decision(self, msg):
        self.steps += 1
        sample = json.loads(msg.data)
        self.mode = sample["mode"]
        self.stopped |= sample["visited"]

    def ready(self):
        nodes = {
            i.node_name for i in self.get_subscriptions_info_by_topic("/input_prompt")
        }
        return (
            "lvlm_node" in nodes
            and {"mapping_server", "uavon_monitor"}.issubset(nodes)
            and (not (root / "bag.pid").exists() or "uavon_recorder" in nodes)
            and self.correction.get_subscription_count()
            and self.offset.get_subscription_count()
            and self.phase.get_subscription_count() >= 2
            and self.count_publishers("/uavon/scores")
        )

    def run(self):
        deadline = time.monotonic() + 90
        while not self.ready():
            if time.monotonic() > deadline:
                raise RuntimeError("Missing planner, monitor, policy or LVLM")
            rclpy.spin_once(self, timeout_sec=0.1)
        pos, yaw = wait_hover(self.correction)
        baseline = client.simGetCollisionInfo("robot_1").time_stamp
        length = turn = 0.0
        collision = False
        nearest = distance(pos, task["pose"])
        started = last = time.monotonic()
        scan_start = None
        scanning = True
        motion_start = None
        anchor = pos

        def entry():
            return {
                "frame": self.steps,
                "move_distance": length,
                "distance_to_end": distance(pos, task["pose"]),
                "is_collision": collision,
                "closest_distance": nearest,
                "position": pos,
                "mode": self.mode,
                "elapsed_s": time.monotonic() - started,
                "scan_degrees": math.degrees(turn),
                "plans": self.plans,
            }

        trace = [entry()]
        self.phase.publish(String(data="scan"))
        self.prompt.publish(String(data=task["query"]))
        print("Mapping", task["query"], trace[0])
        with (root / "samples.jsonl").open("w", buffering=1) as samples:
            while not collision and not self.stopped:
                rclpy.spin_once(self, timeout_sec=0.05)
                now = time.monotonic()
                new, heading = state()
                length += math.dist(pos, new)
                pos = new
                nearest = min(nearest, distance(pos, task["pose"]))
                hit = client.simGetCollisionInfo("robot_1")
                collision = hit.has_collided and hit.time_stamp > baseline
                if collision:
                    print("CONTACT", hit.object_name, hit.impact_point, hit.normal)
                samples.write(json.dumps([now - started, *pos, heading]) + "\n")
                if scanning and self.cells:
                    if scan_start is None:
                        scan_start = now
                        print("Starting yaw scan", entry())
                        yaw = heading
                    turn += yaw_change(yaw, heading)
                    yaw = heading
                    # Follow a smooth 12 deg/s yaw reference. Gate on measured
                    # rotation, including lag, instead of releasing on a timer.
                    offset = scan_reference(now - scan_start, turn)
                    self.offset.publish(Float64(data=offset))
                    if self.plans:
                        raise RuntimeError("Unexpected waypoint during initial scan")
                    if scan_complete(now - scan_start, turn) and not collision:
                        scanning = False
                        self.offset.publish(Float64(data=0.0))
                        print("Full turn verified", entry())
                        self.phase.publish(String(data="search"))
                    elif now - scan_start > 65:
                        raise RuntimeError(
                            f"Yaw control did not complete scan: {math.degrees(turn)} degrees"
                        )
                if not scanning and self.plans and not collision and not self.stopped:
                    if motion_start is None or math.dist(anchor, pos) > 1.0:
                        motion_start, anchor = now, pos
                    elif now - motion_start > 120:
                        raise RuntimeError(
                            "No flight progress for 120 s. Requeue trial"
                        )
                exhausted = budget_reached(length, self.plans)
                if (
                    self.steps > trace[-1]["frame"]
                    or collision
                    or exhausted
                    or self.stopped
                ):
                    trace.append(entry())
                    last = now
                    print(trace[-1])
                if exhausted:
                    break
                if now - last > 40:
                    raise RuntimeError("Stale policy. Excluding incomplete trial")
        save(root / "logs" / task["scene"], task, trace, self.stopped)


if __name__ == "__main__":
    rclpy.init(args=[])
    node = Evaluator()
    try:
        node.run()
    finally:
        node.offset.publish(Float64(data=0.0))
        node.phase.publish(String(data="finished"))
        time.sleep(0.2)
        node.destroy_node()
        rclpy.shutdown()
