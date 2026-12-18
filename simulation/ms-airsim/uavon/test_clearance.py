"""Regression tests for the forward depth MIGHTY adapter."""

import math
import unittest
from types import SimpleNamespace

import numpy as np

from clearance import damp_approach, limit_tracking, local_obstacles, near_returns
from lidar import body_points
from route import start_correction


class TrackingTests(unittest.TestCase):
    def setUp(self):
        self.origin = np.array([4.0, 2.0, 10.0])

    def follow(self, offset, obstacles=(), yaw=0.0, fresh=True):
        points = self.origin + np.array(obstacles).reshape(-1, 3)
        nearby = local_obstacles(points, self.origin)
        return limit_tracking(
            self.origin, self.origin + offset, yaw, nearby, fresh, 1.0
        )

    def test_airsim_lidar(self):
        raw = [1, 2, -3, -2, -1, 0, 0.2, 0, 0, np.nan, 1, 2, 1, 2, np.inf]
        points = body_points(raw)
        np.testing.assert_allclose(points, [[1, -2, 3], [-2, 1, 0]])
        self.assertEqual(points.dtype, np.float32)
        self.assertEqual(body_points([]).shape, (0, 3))

    def test_first_turn_in_place(self):
        target, yaw, mode = self.follow([-5, 2, 0])
        np.testing.assert_allclose(target, self.origin)
        self.assertEqual(mode, "turn")
        self.assertGreater(yaw, 0)
        self.assertLess(yaw, math.pi / 4)

    def test_wrap_and_step_limit(self):
        target, yaw, mode = self.follow([-5, -0.01, 0], yaw=math.pi - 0.01)
        self.assertAlmostEqual(float(np.linalg.norm(target - self.origin)), 1.0)
        self.assertLess(abs(yaw - math.pi), 0.02)
        self.assertEqual(mode, "track")

    def test_brake_and_escape(self):
        for offset, obstacle in [
            ([5, 0, 0], [0.95, 0.1, 0]),
            ([0, 0, -4], [0, 0, -0.8]),
        ]:
            target, _, mode = self.follow(offset, [obstacle])
            np.testing.assert_allclose(target, self.origin)
            self.assertEqual(mode, "brake")
        target, _, mode = self.follow([3, 0, 0], [[-0.6, 0, 0], [0.2, 1.4, 0]])
        self.assertEqual(mode, "track")
        self.assertAlmostEqual(target[0], 5.0)

    def test_optical_frame(self):
        ninety = SimpleNamespace(x=0, y=0, z=math.sqrt(0.5), w=math.sqrt(0.5))
        pts = np.array([[0.06, 0.1, 0.6], [0.06, 0, 5.0]])
        np.testing.assert_allclose(
            near_returns(pts, self.origin, ninety), [self.origin + [0.0, 1.0, -0.1]]
        )
        self.assertEqual(near_returns(pts[1:], self.origin, ninety).shape, (0, 3))

    def test_stale_grid(self):
        target, _, mode = self.follow([1, 0, 0], fresh=False)
        np.testing.assert_allclose(target, self.origin)
        self.assertEqual(mode, "stale")

    def test_brake_during_turn(self):
        near = self.origin + np.array([[1.5, 0, 0]])
        target, braking = damp_approach(
            self.origin, self.origin, np.array([1.0, 0.0, 0.0]), near
        )
        self.assertTrue(braking)
        self.assertLess(target[0], self.origin[0])
        retreat = self.origin + [-0.4, 0, 0]
        target, braking = damp_approach(
            self.origin, retreat, np.array([1.0, 0.0, 0.0]), near
        )
        np.testing.assert_allclose(target, retreat)

    def test_descent_and_surface(self):
        command = self.origin + [0.0, 0.0, -1.0]
        target, braking = damp_approach(self.origin, command, np.zeros(3), [])
        self.assertFalse(braking)
        self.assertAlmostEqual(target[2], self.origin[2] - 0.45)
        target, braking = damp_approach(
            self.origin,
            command,
            np.array([0.0, 0.0, -0.55]),
            self.origin + np.array([[0.1, 0.1, -1.22]]),
        )
        self.assertTrue(braking)
        self.assertGreater(target[2], self.origin[2])

    def test_hover(self):
        start = [-2.0, 7.0, -10.0]
        np.testing.assert_allclose(
            start_correction([-2.1, 6.8, -9.7], start), [0.2, 0.1, 0.3]
        )
        self.assertAlmostEqual(math.hypot(*start_correction([0, 0, 0], start)), 0.65)
