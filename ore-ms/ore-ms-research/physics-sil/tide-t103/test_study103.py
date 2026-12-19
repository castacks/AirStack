"""Checks for frozen membership, transfer, support, and PnP parity."""
import unittest

import cv2
import numpy as np
from numpy.testing import assert_allclose

import study103 as study
from information import lift, pose_jacobian


class DecisionTests(unittest.TestCase):
    def test_membership_distinguishes_reordering_from_replacement(self):
        groups = study.membership([[0, 1, 2], [2, 1, 0], [0, 1, 3]])
        self.assertEqual(groups["G0_G1"], {"shared": 3, "changed": 0, "jaccard": 1.,
                                           "order_changed": True})
        self.assertEqual(groups["G1_G2"]["changed"], 1)
        self.assertAlmostEqual(groups["G0_G2"]["jaccard"], .5)
        self.assertIsNone(study.membership([[], [], []])["G0_G2"]["jaccard"])

    def test_recovers_pixel_information_from_normalized_pose_terms(self):
        k = np.array([[675., 7., 320.], [0., 690., 240.], [0., 0., 1.]])
        j = pose_jacobian(np.array([[1., -.2, 2.], [-2., .1, 8.]]), k)
        known = np.array([[[2., .8], [.8, 4.]], [[3., -2.], [-2., 5.]]])
        assert_allclose(study.pixel_information(lift(known, j), j), known)
        np.testing.assert_array_equal(study.relative_change(lift(known, j), lift(known, j)), [0., 0.])
        self.assertTrue(np.isnan(study.relative_change(np.eye(6), np.zeros((6, 6)))))

    def test_weak_axis_requires_identifiable_single_direction(self):
        base = np.diag([1., 2., 3., 4., 5., 6.])
        other = np.diag([2., 1., 3., 4., 5., 6.])
        self.assertAlmostEqual(study.weak_angle(base, other), 90.)
        self.assertAlmostEqual(study.weak_angle(base, base), 0.)
        self.assertIsNone(study.weak_angle(base, np.eye(6)))
        self.assertIsNone(study.weak_angle(base, np.zeros((6, 6))))

    def test_realized_terms_and_offline_reference_share_budget(self):
        terms = np.zeros((3, 6, 6))
        terms[1:] = np.stack([np.eye(6), 2*np.eye(6)])
        outcomes, oracle, _ = study.score_choices(
            [[0, 1], [2, 1], [0, 2]], np.ones((3, 3)), np.zeros((3, 2)),
            np.array([False, True, True]), np.array([1, 2]), terms, np.eye(3), np.eye(4), True)
        self.assertEqual(outcomes["G0"]["valid_tracks"], 1)
        self.assertEqual(outcomes["G1"]["observability"]["eigenvalues"][0], 3)
        self.assertEqual(outcomes["G2"]["offline_reference_regret"], 1)
        self.assertEqual(oracle["value"], 3)
        self.assertEqual(outcomes["G2"]["pose"]["status"], "insufficient_support")

    def test_pnp_parity_and_residual(self):
        k = np.array([[500., 0., 320.], [0., 500., 240.], [0., 0., 1.]])
        xyz = np.random.default_rng(103).uniform([-2., -2., 4.], [2., 2., 9.], (16, 3))
        r, t = np.array([.02, -.03, .005]), np.array([.05, .07, -.01])
        pixels = cv2.projectPoints(xyz, r, t, k, None)[0][:, 0]
        pixels[-1] += [30., -30.]
        reference = np.eye(4)
        reference[:3, :3], reference[:3, 3] = cv2.Rodrigues(r)[0], t
        result = study.assess_pose(xyz, pixels, k, reference)
        baseline = study.frozen.assess_pose(xyz, pixels, k, reference)
        self.assertEqual({k: result[k] for k in baseline}, baseline)
        self.assertEqual(result["status"], "estimated")
        self.assertEqual(result["inliers"], 15)
        self.assertLess(result["inlier_reprojection_median_px"], 1e-5)

    def test_exploratory_disposition_requires_both_controls(self):
        def example(choices, support):
            return {"encoding": "RGB-E0", "membership": study.membership(choices),
                    "arms": {arm: {"selected": 2, "supported_patches": support} for arm in study.ARMS}}
        def decide(rows, lo_g0, lo_g1):
            primary = {"comparisons": {"G0": {"relative_ci": [lo_g0, .15]},
                                      "G1": {"relative_ci": [lo_g1, .15]}}}
            return study.disposition(rows, study.decision_counts(rows), primary)
        same = example([[0, 1], [1, 0], [0, 1]], 1)
        changed = example([[0, 1], [1, 0], [0, 2]], 1)
        unsupported = example([[0, 1], [1, 0], [0, 2]], 0)
        self.assertEqual(decide([same], .1, .1), "C")
        self.assertEqual(decide([unsupported], .1, .1), "D")
        self.assertEqual(decide([changed], .06, .049), "B")
        self.assertEqual(decide([changed], .06, .05), "A")
        self.assertEqual(decide([same]*99+[changed], .01, .01), "C")


if __name__ == "__main__":
    unittest.main()
