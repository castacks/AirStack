"""Focused checks of the locked forecast-mismatch design and scorer."""
import ast
import unittest

import numpy as np

from evaluate import bands, coverage_class, crps, roster, wilson
from study import HERE, PLAN, CONFIG, project, verify_sources


class ForecastMismatchTests(unittest.TestCase):
    def test_source_pins_and_nominal_parameters(self):
        verify_sources()
        self.assertEqual(PLAN["tau_s"]["C0"], CONFIG["tau_s"])
        self.assertEqual(PLAN["tau_s"]["C2"], CONFIG["slow_tau_s"])
        self.assertEqual(PLAN["stationary_sd"], CONFIG["sigma"])
        self.assertIn(PLAN["horizon_s"], CONFIG["horizons_s"])

    def test_independent_scorer_import_boundary(self):
        tree = ast.parse((HERE / "evaluate.py").read_text())
        imports = {node.module for node in ast.walk(tree) if isinstance(node, ast.ImportFrom)}
        imports |= {alias.name for node in ast.walk(tree) if isinstance(node, ast.Import) for alias in node.names}
        self.assertFalse({"predict", "scores", "dynamics", "adapters", "forward"} & imports)

    def test_empirical_scores_exact_small_case(self):
        draws = np.array([[0., 1.]])
        np.testing.assert_array_equal(bands(draws), [[.05], [.95]])
        np.testing.assert_array_equal(crps(draws, np.array([.5])), [.25])

    def test_zero_latent_gives_half_burden(self):
        np.testing.assert_array_equal(project(np.zeros((3, 5)), 6), np.repeat(.5, 3))

    def test_coverage_classification_and_bad_roster(self):
        for hits, verdict in ((4500, "CALIBRATED"), (4900, "OVERCOVERAGE"), (4000, "UNDERCOVERAGE"),
                              (4600, "INCONCLUSIVE")):
            self.assertEqual(coverage_class(wilson(hits, 5000, 3)), verdict)
        with self.assertRaisesRegex(ValueError, "realization"):
            roster([{"realization": "1"}])


if __name__ == "__main__":
    unittest.main()
