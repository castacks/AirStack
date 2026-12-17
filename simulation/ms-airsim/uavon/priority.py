"""Waypoint ownership for the AirStack UAV-ON RAVEN sidecar."""

from types import SimpleNamespace

import numpy as np
from route import constrain

# Index in RAVEN's two-pose route and arrival radius in metres.
# The ray search goal is 6 m along the ray. The second pose extends its heading.
ARRIVAL = {
    "Voxel-based": (-1, 3.0),
    "Ray-based": (0, 4.0),
    "LVLM-guided": (-1, 4.0),
    "Frontier-based": (0, 5.0),
}


def xyz(pose):
    p = pose.pose.position
    return np.array([p.x, p.y, p.z])


class PriorityGoals:
    def __init__(self, manager, limits):
        self.manager = manager
        self.limits = limits
        self.owner = None
        self.targets = None
        self.path = None

    def release(self, publishers, reason):
        if self.owner is None:
            return
        print("Waypoint released", self.owner, reason, flush=True)
        if self.owner == "Ray-based":
            self.manager.ray_behavior.clear_filtered_rays(publishers["filtered_rays"])
        if self.owner == "Voxel-based":
            self.manager.voxel_behavior._locked_cluster = None
        self.owner = None
        self.path = None

    def reached(self, mode, path, position):
        index, radius = ARRIVAL[mode]
        return np.linalg.norm(position - xyz(path.poses[index])) < radius

    def select(self, cur_pose, **context):
        pub = context["publisher_dict"]
        targets = tuple(context["target_objects"] or ())
        if targets != self.targets:
            self.release(pub, "query changed")
            self.targets = targets
        if not targets:
            return "Waiting"
        if self.owner and self.reached(self.owner, self.path, cur_pose):
            if self.owner == "Voxel-based":
                # Follow a transient detection to its goal but only count a
                # visit if the original cluster is still supported on arrival.
                voxel = self.manager.voxel_behavior
                voxel.condition_check(**context)
                if voxel._locked_cluster is not None:
                    voxel.visited_clusters.append(voxel._locked_cluster)
                    voxel._refresh_unvisited()
                    self.release(pub, "voxel visit")
                    return "Voxel-based"
            self.release(pub, "arrived")

        for behavior in self.manager.behaviors:
            mode = behavior.name
            if mode == self.owner:
                return mode
            if not behavior.condition_check(**context):
                continue

            # A detection alone does not preempt the active goal. In particular,
            # a high-scoring ray can fail the forward-direction test.
            routes = []
            publishers = dict(pub, path=SimpleNamespace(publish=routes.append))
            try:
                behavior.execute(
                    context["mapper"],
                    {"cur_pose": cur_pose, "target1": None, "target2": None},
                    False,
                    publishers,
                    context["subscriber_dict"],
                )
            except (RuntimeError, ValueError) as exc:
                if mode != "Frontier-based" or not any(
                    s in str(exc)
                    for s in ("non-empty TensorList", "Found array with 0 sample")
                ):
                    raise
                continue
            if not routes:
                continue
            path = routes[-1]
            if not constrain([p.pose.position for p in path.poses], *self.limits):
                continue
            if mode != "Voxel-based" and self.reached(mode, path, cur_pose):
                if mode == "Ray-based":
                    behavior.clear_filtered_rays(pub["filtered_rays"])
                continue
            self.release(pub, "preempted by " + mode)
            self.owner, self.path = mode, path
            print(
                "Waypoint locked", mode, xyz(path.poses[ARRIVAL[mode][0]]), flush=True
            )
            return mode
        return "Frontier-based"

    def publish(self, publishers, now):
        if self.path is None:
            return False, None, None
        self.path.header.stamp = now
        for pose in self.path.poses:
            pose.header.stamp = now
        publishers["path"].publish(self.path)
        return True, xyz(self.path.poses[0]), xyz(self.path.poses[-1])
