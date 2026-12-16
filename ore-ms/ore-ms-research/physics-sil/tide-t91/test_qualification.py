"""Verify the separate forecast, proposal, and admission outcomes."""
import json
import unittest

from projection_adapter import HERE, raster
from run import digest


class QualificationTest(unittest.TestCase):
    def test_adapter_requires_explicit_domain(self):
        with self.assertRaisesRegex(ValueError,"explicit"):
            raster(9101,True)

    def test_frozen_checkpoint_is_a_forecaster(self):
        record = json.loads((HERE/"receipt.json").read_bytes())
        checkpoint = record["checkpoint"]
        self.assertEqual(checkpoint["guard"]["flags"],"domain_unknown")
        self.assertEqual(checkpoint["matched_shapes"],[[5,5]]*3)
        self.assertFalse(checkpoint["candidate_head"])
        provenance = json.loads((HERE/"checkpoint-provenance.json").read_bytes())
        pin = provenance["frozen_m09"]
        self.assertEqual(digest((HERE/pin["path"]).resolve()),pin["sha256"])
        self.assertEqual(digest(HERE/"PROTOCOL.md"),record["protocol_sha256"])

    def test_software_proposal_is_distinct_from_issuance(self):
        record = json.loads((HERE/"receipt.json").read_bytes())
        scene = record["current_perception"]
        self.assertEqual(scene["independent_target_hits"],[9,0])
        self.assertEqual(scene["matched_center_frontends"],["B01","B02"])
        self.assertEqual(scene["a01_prequalification"][0]["x"],"16.0")
        self.assertEqual(scene["a01_prequalification"][0]["y"],"12.0")
        self.assertEqual(scene["primary_a01_bin"],5)
        self.assertIsNone(scene["primary_a01_bin_probability"])
        self.assertEqual([d["reason"] for d in scene["a01"]],
                         ["unqualified_score_bin","no_candidate"])
        self.assertTrue(scene["scorer_read_denied"])

    def test_conditioned_forecast_and_fail_closed_receipt(self):
        record = json.loads((HERE/"receipt.json").read_bytes())
        forecast = record["conditioned_forecast"]
        self.assertGreater(forecast["ess"],24)
        self.assertEqual(forecast["target_ns"],record["t08"]["decision"]["observation"]["end_ns"])
        self.assertIsNone(forecast["arrival_ns"])
        self.assertIsNone(record["t08"]["decision"]["association"])
        self.assertEqual(record["t08"]["admission"]["reason"],"missing_candidate_path")
        for mode in ("disabled","missing","invalid"):
            self.assertTrue(record["t54"][mode]["baseline_byte_parity"])
        self.assertEqual(record["t54"]["invalid_control_t08"]["reason"],"forecast_path")
