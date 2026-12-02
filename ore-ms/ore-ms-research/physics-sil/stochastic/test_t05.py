"""Focused contract and negative checks for the offline T05 verifier."""
import ast
import json
import math
import unittest

import numpy as np

import covariance
from run import HERE, interval, load_pinned_config


class StochasticContractTests(unittest.TestCase):
    def setUp(self):
        self.plan = json.loads((HERE / "plan.json").read_text())
        self.field = load_pinned_config("m06", self.plan["m06_config_sha256"])["field"]

    def test_reference_import_boundary(self):
        tree = ast.parse((HERE / "covariance.py").read_text())
        imported = {alias.name.split(".")[0] for node in ast.walk(tree) if isinstance(node, ast.Import)
                    for alias in node.names}
        from_modules = {node.module.split(".")[0] for node in ast.walk(tree) if isinstance(node, ast.ImportFrom)}
        self.assertEqual(imported | from_modules, {"math", "statistics", "numpy", "scipy"})

    def test_covariance_transport_and_wrap(self):
        nominal = covariance.standard_covariance(self.field, self.plan)
        unadvected = covariance.standard_covariance(self.field, self.plan, velocity=0)
        index = {point[0]: i for i, point in enumerate(self.plan["points"])}
        np.testing.assert_array_equal(nominal, nominal.T)
        np.testing.assert_array_equal(np.diag(nominal), np.ones(len(nominal)))
        self.assertTrue(np.all(np.linalg.eigvalsh(nominal) > 0))
        self.assertAlmostEqual(nominal[0, index["comove_6"]], math.exp(-1), places=14)
        self.assertAlmostEqual(unadvected[0, index["fixed_6"]], math.exp(-1), places=14)
        self.assertLess(nominal[0, index["fixed_6"]], unadvected[0, index["fixed_6"]])
        self.assertAlmostEqual(covariance.spatial_kernel(16, 64, self.field["weights"]), -.1, places=14)
        self.assertAlmostEqual(covariance.spatial_kernel(80, 64, self.field["weights"]), -.1, places=14)

    def test_deterministic_reference_replay_and_disjoint_seed_ranges(self):
        cov = covariance.standard_covariance(self.field, self.plan)
        seed = self.plan["reference_seed"]
        np.testing.assert_array_equal(covariance.draw(cov, 32, seed), covariance.draw(cov, 32, seed))
        self.assertFalse(np.array_equal(covariance.draw(cov, 32, seed), covariance.draw(cov, 32, seed + 1)))
        first = self.plan["subject_seed_start"]
        last = first + self.plan["cases_per_arm"] - 1
        reference_seeds = {self.plan[key] for key in ("reference_seed", "no_advection_seed", "slow_seed")}
        self.assertEqual(len(reference_seeds), 3)
        self.assertTrue(all(not first <= s <= last + 1_000_000 for s in reference_seeds))

    def test_missing_and_mismatched_pin(self):
        with self.assertRaisesRegex(ValueError, "configuration pin mismatch"):
            load_pinned_config("m05", self.plan["m06_config_sha256"])

    def test_interval_decision(self):
        for delta, se, expected in ((.01, .002, "SUPPORTED"), (-.09, .002, "CONTRADICTED"),
                                    (.035, .004, "NOT YET TESTABLE")):
            self.assertEqual(interval(delta, se, 0., .04, 3)["verdict"], expected)


if __name__ == "__main__":
    unittest.main()
