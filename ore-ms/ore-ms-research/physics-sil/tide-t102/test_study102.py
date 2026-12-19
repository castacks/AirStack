"""Analytical checks for units, admission, and conditional decision plumbing."""
import unittest

import cv2
import numpy as np
from numpy.testing import assert_allclose, assert_array_equal

from information import (LENGTH_M, RESIDUAL_SD, covariance, diagnostics, lift,
                         local_information, patch_information, pose_jacobian, spectrum)
from study102 import (BUDGET, assess_pose, columns, greedy, issue_candidates,
                      material, prior, reencode, track)
from model import Image, medium


class InformationTests(unittest.TestCase):
    def test_correlated_noise_is_whitened(self):
        g = np.array([[1., 2.], [2., -1.], [0., 3.]])
        c = np.array([[1., .3, 0.], [.3, 2., .5], [0., .5, 1.]])
        information = local_information(g, c)
        assert_allclose(information, g.T @ np.linalg.solve(c, g))
        assert_allclose(information, information.T)
        assert_allclose(covariance(information) @ information, np.eye(2), atol=1e-15)
        with self.assertRaises(ValueError):
            local_information(g, np.triu(c))
        with self.assertRaises(np.linalg.LinAlgError):
            local_information(g, np.zeros((3, 3)))

    def test_aperture_direction_and_attenuation(self):
        y, x = np.indices((7, 7))
        for patch, directional in ((x, [1, 0]), (y, [0, 1]), (x+y, [1, 1])):
            signal = patch*.04
            expected = 25*np.outer(directional, directional)*(.04/RESIDUAL_SD)**2
            measured = patch_information(signal)
            assert_allclose(measured, expected)
            assert_allclose(patch_information(.4*signal+.25), .4**2*measured, atol=1e-12)
            self.assertIsNone(covariance(measured))
        assert_array_equal(patch_information(np.ones((7, 7))), np.zeros((2, 2)))

    def test_projection_jacobian_with_mixed_units_and_coupling(self):
        k = np.array([[500., 5., 320.], [0., 510., 240.], [0., 0., 1.]])
        pts = np.array([[.4, -.2, 1.1], [1., 3., 8.], [-2., 5., 9.], [3., 0., 5.]])

        def project(q):
            t, r = q[:3]*LENGTH_M, q[3:]
            camera = pts @ cv2.Rodrigues(r)[0].T + t
            px = camera @ k.T
            return px[:, :2]/px[:, 2, None]

        eps = 1e-6
        finite = np.stack([(project(eps*q)-project(-eps*q))/(2*eps) for q in np.eye(6)], axis=-1)
        jacobian = pose_jacobian(pts, k)
        assert_allclose(jacobian, finite, atol=2e-5, rtol=1e-8)
        center = pose_jacobian(np.array([[0., 0., LENGTH_M], [0., 0., 2*LENGTH_M]]), k)
        assert_allclose(center[0, :, :3], 2*center[1, :, :3])
        assert_allclose(center[0, :, 3:], center[1, :, 3:])
        terms = lift(np.tile(np.eye(2), (len(pts), 1, 1)), jacobian)
        matrix = terms.sum(axis=0)
        assert_allclose(matrix, matrix.T)
        self.assertTrue(np.all(np.linalg.eigvalsh(matrix) > 0))
        summary = diagnostics(matrix)
        self.assertEqual(summary["rank"], 6)
        self.assertGreater(summary["coupling_frobenius"], 0.)
        inverse = covariance(matrix)
        assert_allclose(summary["translation_with_rotation_nuisance"], spectrum(np.linalg.inv(inverse[:3, :3])))
        assert_allclose(summary["rotation_with_translation_nuisance"], spectrum(np.linalg.inv(inverse[3:, 3:])))
        singular = diagnostics(np.zeros((6, 6)))
        self.assertIsNone(singular["condition"])
        self.assertIsNone(singular["translation_with_rotation_nuisance"])
        assert_array_equal(singular["weakest_projector"], np.eye(6))

    def test_covariance_expectation_is_distinct_and_singular_cases_abstain(self):
        matrices = [np.diag([a, 2.]) for a in (1., 4.)]
        self.assertAlmostEqual(covariance(np.mean(matrices, axis=0))[0, 0], .4)
        self.assertAlmostEqual(np.mean([covariance(m)[0, 0] for m in matrices]), .625)
        self.assertIsNone(covariance(np.diag([1., 1e-12])))

    def test_issue_transform_and_slant_against_frozen_operator(self):
        state = np.linspace(-.4, .5, prior.MODEL.size)
        depth = np.array([2.34, 5.67, 8.5])
        slant = depth * [1., 1.04, 1.12]
        for time in (0., .49):
            assert_allclose(columns(state[None], time, depth, slant)[0], medium(depth, state, time)*slant,
                            atol=1e-14, rtol=1e-14)
        for encoding, raw in (("RGB-E0", np.arange(147, dtype=np.uint8).reshape(1, 7, 7, 3)),
                              ("RGB-E1", np.full((1, 7, 7, 3), 200, dtype=np.uint8)),
                              ("LWIR-E0", np.arange(49, dtype=np.uint16).reshape(1, 7, 7))):
            clear = np.ones((1, 1, 7, 7, 4))
            output, clipped, size = reencode(raw, clear, clear, encoding)
            assert_array_equal(output[0], raw)
            self.assertEqual((clipped, size), (0, raw.size))
        tx = np.ones((1, 1, 7, 7, 4))
        tx[..., :3] = np.linspace(.4, .9, 7)[None, :, None]
        raw = np.full((1, 7, 7, 3), 50, dtype=np.uint8)
        changed, _, _ = reencode(raw, np.ones_like(tx), tx, "RGB-E0")
        self.assertGreater(patch_information(changed[0, ..., 0]/255.)[0, 0, 0], 0.)

    def test_empty_support_and_deterministic_budget(self):
        z = np.ones((20, 20))*11
        raw = np.full((20, 20), 1, dtype=np.uint8)
        k = np.diag([50., 50., 1.])
        image = Image.build(raw, z, np.ones(z.shape, dtype=bool), k)
        centers, points, patches, *_ = issue_candidates(raw, raw, image, k)
        self.assertEqual(len(centers), 0)
        self.assertEqual(patch_information(patches).shape, (0, 2, 2))
        _, _, jacobians, indices, _ = track(raw, raw, centers, image, k)
        self.assertEqual(len(indices), 0)
        self.assertEqual(lift(np.empty((0, 2, 2)), jacobians).shape, (0, 6, 6))
        self.assertEqual(greedy(np.tile(np.eye(6), (20, 1, 1))), list(range(BUDGET)))
        self.assertEqual(assess_pose(points, centers, k, np.eye(4))["status"], "insufficient_support")
        self.assertFalse(material([]))
        comparison = {"relative_ci": [-.11, -.08]}
        passing = {"encoding": "RGB-E0", "changing_geometry": {"G2_comparisons": [comparison]*2}}
        self.assertTrue(material([passing]))
        comparison["relative_ci"] = [-.11, -.04]
        self.assertFalse(material([passing]))

    def test_pnp_uses_realized_correspondences(self):
        k = np.array([[500., 0., 320.], [0., 500., 240.], [0., 0., 1.]])
        points = np.random.default_rng(102).uniform([-2., -2., 4.], [2., 2., 9.], (18, 3))
        r, t = np.array([.02, -.03, .005]), np.array([.05, .07, -.01])
        pixels = cv2.projectPoints(points, r, t, k, None)[0][:, 0]
        reference = np.eye(4)
        reference[:3, :3], reference[:3, 3] = cv2.Rodrigues(r)[0], t
        result = assess_pose(points, pixels, k, reference)
        self.assertEqual(result["status"], "estimated")
        self.assertEqual(result["inliers"], len(points))
        self.assertLess(result["nominal_translation_m"], 1e-6)
        self.assertLess(result["nominal_rotation_deg"], 1e-5)


if __name__ == "__main__":
    unittest.main()
