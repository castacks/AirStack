"""Use world pose for staging, without counting the takeoff as travel."""

import json
import math

import airsim

client = airsim.MultirotorClient(timeout_value=5)
pose = client.simGetObjectPose("robot_1").position
with open("/out/episode.json") as stream:
    target = json.load(stream)["start_pose"]["start_position"]
if math.hypot(pose.x_val - target[0], pose.y_val - target[1]) > 0.7:
    raise ValueError("Vehicle did not spawn at the requested horizontal position")
with open("/out/launch_ned.json", "w") as stream:
    json.dump([pose.x_val, pose.y_val, pose.z_val], stream)
print(pose.z_val - target[2])
