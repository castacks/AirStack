"""Priority, persistence and arrival checks in the RayFronts environment."""

import unittest
from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np
import torch
from builtin_interfaces.msg import Time
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path
from priority import PriorityGoals
from rayfronts.behaviors.ray_behavior import RayBehavior


def route(x, z=1.0):
    path = Path()
    for px in (x, x + 5.0):
        p = PoseStamped()
        p.pose.position.x = float(px)
        p.pose.position.z = float(z)
        path.poses.append(p)
    return path


class TestPriority(unittest.TestCase):
    def setUp(self):
        self.modes = ["Voxel-based", "Ray-based", "LVLM-guided", "Frontier-based"]
        self.b = []
        for index, mode in enumerate(self.modes):
            b = Mock()
            b.name = mode
            b.condition_check.return_value = False
            b.execute.side_effect = (
                lambda m, pts, locked, pub, sub, x=10 * (index + 1): pub[
                    "path"
                ].publish(route(x))
            )
            self.b.append(b)
        self.manager = SimpleNamespace(
            behaviors=self.b, ray_behavior=self.b[1], voxel_behavior=self.b[0]
        )
        self.policy = PriorityGoals(self.manager, (0.5, 14.0))
        self.pub = {"path": Mock(), "filtered_rays": Mock()}
        self.context = {
            "mapper": None,
            "target_objects": ["truck"],
            "publisher_dict": self.pub,
            "subscriber_dict": {},
        }
        self.b[3].condition_check.return_value = True

    def step(self, x=0.0, z=1.0):
        mode = self.policy.select(np.array([x, 0.0, z]), **self.context)
        self.policy.publish(self.pub, Time())
        return mode

    def test_priority_and_persistence(self):
        for i in (3, 2, 1, 0):
            b = self.b[i]
            b.condition_check.return_value = True
            self.assertEqual(self.step(), self.modes[i])
            original = self.policy.path
            b.condition_check.return_value = False
            self.assertEqual(self.step(), self.modes[i])
            self.assertIs(self.policy.path, original)
            b.condition_check.return_value = True
            self.assertEqual(self.step(), self.modes[i])
            self.assertIs(self.policy.path, original)
            b.execute.assert_called_once()
        self.b[1].clear_filtered_rays.assert_called_once()
        self.assertEqual(self.pub["path"].publish.call_count, 12)

    def test_score_loss_and_arrival(self):
        self.b[2].condition_check.return_value = True
        self.b[1].condition_check.return_value = True
        self.assertEqual(self.step(), "Ray-based")
        self.b[1].condition_check.return_value = False
        self.assertEqual(self.step(4.0), "Ray-based")
        self.assertEqual(self.step(20.0), "LVLM-guided")
        self.b[2].condition_check.return_value = False
        self.assertEqual(self.step(35.0), "Frontier-based")

    def test_rejected_ray_and_new_query(self):
        self.assertEqual(self.step(), "Frontier-based")
        held = self.policy.path
        self.b[1].condition_check.return_value = True
        self.b[1].execute.side_effect = None
        self.assertEqual(self.step(), "Frontier-based")
        self.assertIs(self.policy.path, held)
        self.context["target_objects"] = ["bus"]
        self.step()
        self.assertIsNot(self.policy.path, held)

    def test_voxel_arrival(self):
        for detected in [True, False]:
            voxel = self.b[0]
            voxel.condition_check.return_value = True
            voxel.visited_clusters = []
            self.assertEqual(self.step(), "Voxel-based")
            voxel._locked_cluster = object() if detected else None
            voxel.condition_check.return_value = detected
            self.step(15.0)
            self.assertEqual(len(voxel.visited_clusters), int(detected))

    def test_ray_mask_alignment(self):
        clock = Mock()
        clock.now.return_value.to_msg.return_value = Time()
        behavior = RayBehavior(lambda: clock)
        # Both point along map X, but the first is behind the vehicle.
        behavior.ray_orig_angles = torch.tensor(
            [[0.0, 0.0, -8.0, 0.0, 0.0], [0.0, 0.0, 10.0, 0.0, 0.0]]
        )
        behavior.indices = torch.tensor([0, 1])
        behavior.execute(
            None,
            {"cur_pose": np.zeros(3), "target1": None, "target2": None},
            False,
            self.pub,
            {},
        )
        path = self.pub["path"].publish.call_args.args[0]
        self.assertAlmostEqual(path.poses[0].pose.position.x, 16.0)
