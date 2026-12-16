"""Independent checks for the T88 adapter and its serialized end-to-end receipt."""
from fractions import Fraction
import hashlib
import json
from pathlib import Path
import sys
import unittest

import numpy as np

from adapter import HERE, P, ROOT, camera_and_hits, format_codes, verify_geometry

RECEIPT = HERE / "receipt.json"
ISSUE_FIELDS = ("R_code", "G_code", "B_code", "lwir_code")


class TransferTest(unittest.TestCase):
    def test_entire_thermal_code_range(self):
        native = np.zeros((16384, 4), dtype=np.uint16)
        native[:, :3] = [1, 241, 4095]
        native[:, 3] = np.arange(16384)
        output, masks = format_codes(native, np.ones(len(native), dtype=bool))
        reference = [round(Fraction(value*4095, 16383)) for value in range(16384)]
        np.testing.assert_array_equal(output[:, 3], reference)
        np.testing.assert_equal(output[:, :3], native[:, :3])
        np.testing.assert_equal(masks[:, 3], [2 if v in (0, 4095) else 1 for v in reference])
        self.assertEqual(masks[100].tolist(), [1, 1, 2, 1])

    def test_absence_and_invalid_codes(self):
        native = np.array([[12, 99, 22, 7500]], dtype=np.uint16)
        result, mask = format_codes(native, np.zeros(1, dtype=bool))
        np.testing.assert_equal(result, np.zeros((1, 4)))
        np.testing.assert_equal(mask, np.zeros((1, 4)))
        native[0, 3] = 16384
        with self.assertRaisesRegex(ValueError, "raster contract"):
            format_codes(native, np.ones(1, dtype=bool))

    def test_frozen_m09_normalization(self):
        sys.path.append(str(ROOT / "m09"))
        from common import raw_codes

        raw = dict(zip(ISSUE_FIELDS, ["876", "991", "750", "2062"], strict=True))
        raw["case"] = "matched"
        np.testing.assert_equal(raw_codes(raw, "joint"), np.array([876, 991, 750, 2062])/4095)
        raw["lwir_code"] = "4095"
        raw["B_code"] = "0"
        self.assertEqual(np.isnan(raw_codes(raw, "joint")).tolist(), [False, False, True, True])

    def test_projection_and_support(self):
        for has_foreground in (False, True):
            _, uv, first, path, projected = camera_and_hits(has_foreground)
            stats = verify_geometry(uv, first, path, projected, has_foreground)
            self.assertEqual(stats["center_path_m"], 4 if has_foreground else 10)
            self.assertEqual(stats["target_projected"], 1)
            self.assertEqual(stats["first_hits"]["target"], 0 if has_foreground else 1)
            self.assertEqual(stats["first_hits"]["absent"], 790)


class ReceiptTest(unittest.TestCase):
    def test_actual_frozen_outputs_and_receipt(self):
        r = json.loads(RECEIPT.read_bytes())
        issue = r["issue_chain"]
        self.assertEqual(issue["m09"]["status"], "abstain")
        self.assertEqual(issue["m08_h2"]["status"], "abstain")
        self.assertEqual(issue["m08_h2"]["flags"], "out_of_domain")
        self.assertFalse(issue["m08_h2"]["burden_samples"])
        self.assertIsNone(issue["forecast_arrival"])
        self.assertEqual([row["status"] for row in issue["m09_control"]], ["issued"]*3)
        current = r["candidate_chain"]
        self.assertEqual(current["primary_a01"]["status"], "abstain")
        self.assertEqual(current["stale_a01"]["status"], "abstain")
        self.assertTrue(current["scorer_access_denied"])
        self.assertEqual(r["primary_t08"]["admission"]["status"], "UNAVAILABLE")
        self.assertEqual(r["primary_t08"]["admission"]["reason"], "missing_candidate_path")
        self.assertEqual(r["controls"]["frozen_positive"]["t08"]["status"], "ADMITTED")
        self.assertEqual(r["controls"]["spatial_mismatch"]["t08"]["reason"], "forecast_path")
        for name, record in (("missing", r["controls"]["missing"]),
                             ("disabled", r["controls"]["disabled"]),
                             ("mismatched", r["controls"]["spatial_mismatch"]["t54"])):
            with self.subTest(name=name):
                self.assertTrue(record["baseline_byte_parity"])

    def test_spatial_support_and_causal_clock(self):
        r = json.loads(RECEIPT.read_bytes())
        t08 = r["primary_t08"]
        d = t08["decision_context"]
        decision = d["decision_ns"]
        cutoff = d["issue"]["time_ns"]
        for modality, path in t08["registered_geometric_paths"].items():
            self.assertEqual(path["origin_m"], [0, 0, 0])
            self.assertEqual(path["end_m"], [10, 0, 0])
            encoded = json.dumps(path, sort_keys=True, separators=(",", ":")).encode()
            self.assertEqual(hashlib.sha256(encoded).hexdigest(), t08["policy"]["path_digests"][modality])
        self.assertEqual(r["controls"]["spatial_mismatch"]["short_path"]["end_m"], [4, 0, 0])
        self.assertIsNone(d["arrival"])
        self.assertIsNone(d["association"])
        for item in d["issue"]["inputs"]:
            self.assertLessEqual(item["observation"]["available_ns"], item["bound_ns"])
            self.assertLessEqual(item["bound_ns"], cutoff)
        for obs in t08["target_modalities"].values():
            self.assertLess(cutoff, obs["start_ns"])
            self.assertEqual(obs["end_ns"] - cutoff, 2_000_000_000)
            self.assertLessEqual(obs["available_ns"], decision)
            self.assertEqual(obs["realization_id"], P["primary"]["realization"])
        self.assertEqual(r["issue_chain"]["issue"]["realization"], P["primary"]["realization"])


if __name__ == "__main__":
    unittest.main()
