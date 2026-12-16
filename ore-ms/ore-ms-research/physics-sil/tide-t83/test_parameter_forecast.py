"""Independent numerical checks against the frozen policy and direct mixtures."""

import json
import math
import unittest

import numpy as np

from assess import C00, HERE, R1, nodes
from parameter_forecast import (ForecastBank, HORIZONS, JointForecast, dynamics, model,
                                normals, predict, propagate)
from test_equivalence import issue_rows


class ForecastChecks(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.rows = issue_rows()

    def test_point_mass_recovers_frozen_policy(self):
        paths, _ = predict.bank(dynamics.CONFIG["tau_s"], dynamics.CONFIG["sigma"])
        bank = ForecastBank([C00], [1], [paths])
        for method in ("joint", "RGB", "LWIR", "persistence", "physics_prior", "climatology"):
            joint, rows = bank.forecast(self.rows["matched"], method)
            frozen = tuple(predict.forecast(self.rows["matched"], method))
            for expected, actual in zip(frozen, rows, strict=True):
                self.assertEqual(expected[:3], actual[:3])
                self.assertAlmostEqual(expected[3], actual[3], places=9)
                np.testing.assert_array_equal(json.loads(expected[4]), json.loads(actual[4]))
            np.testing.assert_allclose(joint.summarize()["between"], 0, atol=1e-30)
            np.testing.assert_allclose(joint.weights.sum(), 1)

    def test_state_parameter_conditioning_by_direct_reference(self):
        parameters = [R1, (0.19, 0.2, .92)]
        priors = (.15, .85)
        draws = normals(83031, 2048)
        bank = ForecastBank.integrate(parameters, priors, draws)
        joint, _ = bank.forecast(self.rows["matched"])
        self.assertIsNotNone(joint)
        logs, _ = predict.log_likelihood(self.rows["matched"], "joint")
        direct = []
        for p, support in zip(priors, bank.issue, strict=True):
            weights, _ = predict.weights(logs, support)
            evidence = []
            for x in support:
                i = min(predict.COUNT - 2, max(0, int(x * predict.COUNT - .5)))
                fraction = min(1, max(0, (x - predict.GRID[i]) * predict.COUNT))
                evidence.append(math.exp((1 - fraction) * logs[i] + fraction * logs[i + 1] - max(logs)))
            direct.append(np.asarray(weights) * p * math.fsum(evidence) / len(support))
        direct = np.asarray(direct)
        direct /= math.fsum(direct.ravel())
        np.testing.assert_allclose(joint.weights, direct, atol=1e-15)
        self.assertGreater(np.max(abs(direct.sum(axis=1) - priors)), 1e-4)
        uniform_state = np.full_like(direct, 1 / direct.shape[1]) * direct.sum(axis=1, keepdims=True)
        self.assertGreater(np.max(abs(joint.weights - uniform_state)), 1e-4)

    def test_mean_covariance_quantiles_and_cross_horizon(self):
        draws = normals(83032, 2048)
        bank = ForecastBank.integrate(nodes(3, "linked_spectrum"), [1, 2, 1], draws)
        joint, _ = bank.forecast(self.rows["matched"])
        summary = joint.summarize()
        paths = joint.paths.reshape(-1, len(HORIZONS))
        mass = joint.weights.ravel()
        mean = np.average(paths, weights=mass, axis=0)
        cov = np.cov(paths, rowvar=False, aweights=mass, ddof=0)
        np.testing.assert_allclose(summary["mean"], mean, atol=1e-14)
        np.testing.assert_allclose(summary["covariance"], cov, atol=1e-14)
        self.assertGreater(np.linalg.eigvalsh(cov)[0], 0)
        self.assertGreater(np.linalg.eigvalsh(summary["between"])[0], -1e-16)
        self.assertGreater(abs(summary["between"][1, 2]), 1e-10)
        for h in range(len(HORIZONS)):
            ranking = sorted(zip(paths[:, h], mass, strict=True))
            for j, prob in enumerate((.025, .5, .975)):
                accum = 0
                for value, weight in ranking:
                    accum += weight
                    if accum >= prob:
                        self.assertEqual(value, summary["quantiles"][h, j])
                        break

    def test_pooled_quantiles_are_not_component_averages(self):
        support = np.array([[[.1] * 5], [[.9] * 5]])
        result = JointForecast(support, np.array([[.25], [.75]]), (), np.ones(2)).summarize()
        np.testing.assert_array_equal(result["quantiles"], [[.1, .9, .9]] * 5)
        np.testing.assert_allclose(result["between"], .12)
        np.testing.assert_allclose(result["within"], 0)

    def test_no_rate_learning_on_fixed_spectrum(self):
        draws = normals(83031, 2048)
        parameters = nodes(5, "rate_only")
        bank = ForecastBank.integrate(parameters, [1, 3, 4, 3, 1], draws)
        np.testing.assert_array_equal(bank.issue, np.broadcast_to(bank.issue[0], bank.issue.shape))
        joint, _ = bank.forecast(self.rows["matched"])
        np.testing.assert_allclose(joint.weights.sum(axis=1), bank.prior, atol=2e-16)
        np.testing.assert_allclose(joint.evidence_relative_to_grid_max,
                                   joint.evidence_relative_to_grid_max[0], atol=0)
        self.assertGreater(np.max(abs(bank.paths[0, :, 2] - bank.paths[-1, :, 2])), 1e-3)

    def test_guards_normalization_and_invalid_input(self):
        draws = normals(83031, 100)
        params = nodes(3, "linked_spectrum")
        for label in ("linked_spectrum", "rate_only"):
            for p in nodes(9, label):
                self.assertAlmostEqual(model(p).point_variance, 1)
                self.assertEqual(model(p).zero_power, .2)
        bank = ForecastBank.integrate(params, [1, 0, 3], draws)
        joint, output = bank.forecast(self.rows["missing"])
        self.assertEqual(output[0][1], "prior_fallback")
        np.testing.assert_allclose(joint.weights.sum(axis=1), [.25, 0, .75])
        self.assertEqual(bank.forecast(self.rows["range_unknown"])[0], None)
        with self.assertRaises(ValueError):
            ForecastBank.integrate(params, [0, 0, 0], draws)
        with self.assertRaises(ValueError):
            propagate((.2, -.03, .1), draws)
        with self.assertRaises(ValueError):
            propagate((.2, .03, 1.1), draws)
        with self.assertRaises(ValueError):
            bank.forecast(self.rows["matched"], "slow_dynamics")

    def test_parameter_refinement_and_independent_reference(self):
        receipt = json.loads((HERE / "results.json").read_text())
        for name in ("rate_only", "linked_spectrum"):
            checks = receipt["forecasts"][name]["integration_discrepancy"]
            for key in ("mean", "variance"):
                self.assertLess(max(checks["order_5"][key]), max(checks["order_3"][key]))
                self.assertLess(max(checks["order_5"][key]), 5e-5)
                self.assertLess(max(checks["independent_stream"][key]), .005)


if __name__ == "__main__":
    unittest.main()
