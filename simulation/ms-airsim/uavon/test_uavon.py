"""Offline checks for the continuous MS AirSim adapter."""

import math
import unittest
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace

from bounds import configure
from data import episode
from route import constrain, face_motion, scan_complete, scan_reference, yaw_change
from score import budget_reached, distance, result


class TrialTests(unittest.TestCase):
    def test_terrain_bounds(self):
        source = (
            Path(__file__).resolve().parents[3]
            / "modules/asm_mighty/mighty_bridge/config"
        )
        with TemporaryDirectory() as tmp:
            for height, ceiling in ((9.4, 14), (15.8, 20)):
                configure(source, Path(tmp), height)
                self.assertIn(
                    f"z_max: {ceiling}.0", Path(tmp, "mighty.yaml").read_text()
                )
                planner = Path(tmp, "mighty.yaml").read_text()
                for setting in (
                    "v_max: 1.0",
                    "inflation_hgp: 1.2",
                    "w_unknown: 2.0",
                    "goal_seen_radius: 1.5",
                ):
                    self.assertIn(" " + setting + " ", planner)
                self.assertIn(
                    f"z_max_unknown: {ceiling + 2}.0",
                    Path(tmp, "global_mapper.yaml").read_text(),
                )

    def test_budget(self):
        for length, plans in ((899.99, 300), (900, 200), (1600, 299), (300, 900)):
            self.assertFalse(budget_reached(length, plans))
        for length, plans in ((900, 300), (900.01, 600), (1000, 300)):
            self.assertTrue(budget_reached(length, plans))

    def test_pose_and_id(self):
        row = {
            "episode_id": "7",
            "true_name": " BusStop",
            "start_pose": {
                "start_quaternionr": [
                    0.0,
                    0.0,
                    0.27740825294681576,
                    -0.9607521330691884,
                ]
            },
        }
        task = episode([row], 7)
        self.assertEqual(task["query"], "bus stop")
        self.assertAlmostEqual(task["yaw_deg"], -32.21116, places=4)
        with self.assertRaises(ValueError):
            episode([row], 0)

    def test_missing_category(self):
        water = dict(
            object_name="SM_Water_Can_17",
            description="cylindrical form",
            start_pose={"start_quaternionr": [0.0, 0.0, 0.0, 1.0]},
        )
        rows = [
            dict(water, episode_id=i, true_name=name)
            for i, name in enumerate(["WaterCan", ""])
        ]
        self.assertEqual(episode(rows, 1)["query"], "water can")
        self.assertEqual(rows[1]["true_name"], "")
        rows.append(dict(water, episode_id=2, true_name="Bucket"))
        with self.assertRaises(ValueError):
            episode(rows, 1)

    def test_single_turn_across_wrap(self):
        self.assertAlmostEqual(
            yaw_change(math.radians(-179), math.radians(179)), math.radians(2)
        )
        self.assertAlmostEqual(scan_reference(15, math.pi), math.pi)
        self.assertAlmostEqual(scan_reference(30, math.tau), math.tau)
        self.assertFalse(scan_complete(29.9, math.tau))
        self.assertFalse(scan_complete(30.0, math.tau - 0.01))
        self.assertTrue(scan_complete(30.0, math.tau))

    def test_altitude_and_heading(self):
        points = [
            SimpleNamespace(x=1.0, y=float(i), z=z)
            for i, z in enumerate([-1.0, 4.0, 25.0])
        ]
        self.assertTrue(constrain(points, 0.5, 14.0))
        self.assertEqual([p.z for p in points], [0.5, 4.0, 14.0])
        self.assertFalse(constrain([], 0.5, 14.0))
        for p in points:
            p.z = 4.0
        route = [SimpleNamespace(position=p, velocity=1.0) for p in points]
        face_motion(route, 0.0, 1.0)
        self.assertEqual(route[1].yaw, 1.0)
        self.assertAlmostEqual(route[2].yaw, math.pi / 2)
        points[0].z = math.nan
        self.assertFalse(constrain(points, 0.5, 14.0))

    def test_success_collision_and_pass_by(self):
        task = {
            "episode_id": "7",
            "query": "bus stop",
            "info": {"geodesic_distance": 50},
        }
        self.assertEqual(distance([0, 0, 0], [[12, 0, 0], [0, 3, 4]]), 5)
        end = {
            "frame": 250,
            "move_distance": 100,
            "distance_to_end": 15,
            "is_collision": False,
        }
        self.assertEqual(result(task, [end], True)["spl"], 0.5)
        self.assertFalse(result(task, [end], False)["success"])
        end.update(distance_to_end=30, closest_distance=15)
        self.assertTrue(result(task, [end], True)["oracle"])
        end["is_collision"] = True
        self.assertFalse(result(task, [end], True)["oracle"])
