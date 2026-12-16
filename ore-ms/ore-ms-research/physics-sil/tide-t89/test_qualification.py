"""Geometry, normalized detector-code law and recorded stop checks."""
import hashlib
import json
import unittest

import numpy as np

from qualify import HERE, code_pmf, geometry


class QualificationTest(unittest.TestCase):
    def test_distinct_connected_target_samples(self):
        result = geometry()
        expected = [[r, c] for r in (11, 12, 13) for c in (15, 16, 17)]
        self.assertEqual(result["target_row_col"], expected)
        self.assertEqual(result["path_m"], 10)
        self.assertGreaterEqual(len(expected), result["minimum_component"])

    def test_gaussian_rails_and_reduced_limit(self):
        p = code_pmf(0, 2.45, 0, 1, 1, True)
        self.assertAlmostEqual(float(p.sum()), 1)
        self.assertGreater(p[0], .5)
        np.testing.assert_array_equal(p, code_pmf(0, 2.45, 0, 1, 1, False))

    def test_issue_signal_noise_and_stop(self):
        receipt = json.loads((HERE/"receipt.json").read_bytes())
        self.assertEqual(receipt["protocol_sha256"],
                         hashlib.sha256((HERE/"PROTOCOL.md").read_bytes()).hexdigest())
        for result in receipt["signals"]:
            self.assertLessEqual(result["mean_reference_relative_error"], 1e-9)
            self.assertLessEqual(result["sigma_reference_relative_error"], 1e-7)
        self.assertLessEqual(max(receipt["issue"]["pmf_mass_error"]), 1e-12)
        self.assertEqual(receipt["issue"]["mask"], [1]*4)
        self.assertEqual(receipt["m07_diagnostic"]["status"], "mismatch")
        self.assertGreater(receipt["m07_diagnostic"]["min_max_residual_sigma"], 5)
        self.assertFalse(receipt["causality"]["future_observation_generated"])
        self.assertIsNone(receipt["candidate"])
        self.assertIsNone(receipt["forecast"])
        self.assertEqual(receipt["t08_admission"], "not_executed_stopped_at_m07")
