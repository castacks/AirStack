"""Independent checks for T82 covariance, conditioning and nonlinear scoring."""

import json
import unittest

import numpy as np

from analysis import (ARMS, GEOMETRIES, HERE, K, LOCAL, SCALES, conditional,
                      conditional_derivative, covariance, information, kl, model,
                      transfer, weighted_cdf_distance)


class Checks(unittest.TestCase):
    def test_transfer_by_quadrature(self):
        nodes, weights = np.polynomial.legendre.leggauss(32)
        for h in (4, 10, 24, 64):
            approximation = weights @ np.exp(1j * (5 + nodes[:, None] * h / 2) * K) / 2
            np.testing.assert_allclose(transfer(K, h), approximation, atol=3e-15)
            np.testing.assert_allclose(transfer(K, h, integral=True), h * approximation, atol=2e-13)
        np.testing.assert_allclose(transfer(K, 0), np.exp(5j * K))
        self.assertEqual(transfer(0, 10, integral=True), 10)

    def test_derivatives_by_finite_difference(self):
        for lengths in GEOMETRIES.values():
            cov, jac = covariance(LOCAL, lengths, .15, .5)
            self.assertGreater(np.linalg.eigvalsh(cov)[0], 0)
            for j, derivative in enumerate(jac):
                step = np.eye(4)[j] * 1e-5
                left = np.r_[LOCAL, np.log(.15)] - step
                right = np.r_[LOCAL, np.log(.15)] + step
                diff = (covariance(right[:3], lengths, np.exp(right[3]), .5)[0]
                        - covariance(left[:3], lengths, np.exp(left[3]), .5)[0]) / 2e-5
                np.testing.assert_allclose(derivative, diff, atol=1e-8)
            n = len(lengths)
            np.testing.assert_array_equal(jac[:2, :n, :n], 0)

    def test_whitened_information_and_integral_invariance(self):
        for lengths in GEOMETRIES.values():
            cov, jac = covariance(LOCAL, lengths, .15, .5)
            scaled, scaled_jac = covariance(LOCAL, lengths, .15, .5, integral=True)
            observed = information(cov, jac[:3], SCALES)
            self.assertEqual(observed["rank"], 3)
            np.testing.assert_allclose(observed["scaled_se_64"],
                                       information(scaled, scaled_jac[:3], SCALES)["scaled_se_64"])
            inv = np.linalg.inv(cov)
            fitted = np.array([[np.trace(inv @ a @ inv @ b) / 2 for b in jac[:3]] for a in jac[:3]])
            se = np.sqrt(np.linalg.inv(fitted).diagonal() / 64)
            np.testing.assert_allclose(np.array(observed["scaled_se_64"]) * SCALES, se)

    def test_conditional_derivatives(self):
        def evaluate(parameters):
            c, derivatives = covariance(parameters, (10, 24), .15, .5)
            y, zy, z = c[:2, :2], c[6:, :2], c[6:, 6:]
            evaluated = conditional(np.zeros(2), np.zeros(6), y, zy, z, [.4, -.3])
            jac = [conditional_derivative(y, zy, d[:2, :2], d[6:, :2],
                                          d[6:, 6:], [.4, -.3]) for d in derivatives[:3]]
            return evaluated, jac

        _, jac = evaluate(LOCAL)
        for i, derivatives in enumerate(jac):
            offset = np.eye(3)[i] * 1e-5
            plus, _ = evaluate(np.array(LOCAL) + offset)
            minus, _ = evaluate(np.array(LOCAL) - offset)
            for derivative, p, m in zip(derivatives, plus, minus, strict=True):
                np.testing.assert_allclose(derivative, (p - m) / 2e-5, atol=1e-8)

    def test_equal_variance_and_expected_kl(self):
        for name, parameters in ARMS.items():
            self.assertAlmostEqual(model(parameters).point_variance, 1, msg=name)
            self.assertEqual(model(parameters).zero_power, .2)
            cov, _ = covariance(parameters, (4, 10), .15, .5)
            self.assertLess(kl(cov, cov), 1e-20)
            self.assertGreater(kl(cov, 2 * cov), 0)

    def test_expected_crps_direct_sum(self):
        actual = np.array([.5, .1, .9])
        truth = np.array([.3, .7])
        weights = np.array([.4, .6])
        score, excess = weighted_cdf_distance(actual, truth, weights)
        cross = np.mean(abs(actual[:, None] - truth) @ weights)
        self_score = np.mean(abs(actual[:, None] - actual)) / 2
        true_score = weights @ abs(truth[:, None] - truth) @ weights / 2
        self.assertAlmostEqual(score, cross - self_score)
        self.assertAlmostEqual(excess, score - true_score)

    def test_forecast_policy_receipt(self):
        result = json.loads((HERE / "results.json").read_text())
        arms = result["forecast"]["arms"]
        self.assertEqual(arms["C00"]["matched"]["0"], arms["C10"]["matched"]["0"])
        self.assertEqual(arms["C01"]["matched"]["0"], arms["C11"]["matched"]["0"])
        for arm in arms.values():
            for row in arm["matched"].values():
                self.assertEqual(row["status"], "conditioned")
                self.assertTrue(0 <= row["burden_mean"] <= 1)
            self.assertTrue(all(row["status"] == "prior_fallback" for row in arm["missing"].values()))
            self.assertTrue(all(row["status"] == "abstain" for row in arm["unknown_range"].values()))


if __name__ == "__main__":
    unittest.main()
