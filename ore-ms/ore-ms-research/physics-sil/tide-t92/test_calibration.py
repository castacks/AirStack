"""Check independence, frozen cutoff and admission from the T92 receipts."""
import hashlib
import unittest

from calibration import correctness, make_map, pass_split, wilson
from study import DEPLOYMENT, HERE, read, roster, select_deployment


class CalibrationTest(unittest.TestCase):
    def test_seeds_and_no_default_override(self):
        a,b = roster(920000),roster(930000)
        seeds = {s for _,s in a+b}
        self.assertEqual(len(seeds),576)
        self.assertNotIn(9101,seeds)
        self.assertEqual(select_deployment(HERE/"unused.json",[]),DEPLOYMENT)

    def test_false_proposal_and_wilson_boundary(self):
        proposal = {"x":"16.0","y":"12.0"}
        self.assertTrue(correctness(proposal,"present"))
        for label in ("absent","hidden"):
            self.assertFalse(correctness(proposal,label))
        self.assertGreater(wilson(0,72)[1],.05)
        self.assertLessEqual(wilson(0,73)[1],.05)
        self.assertIsNone(wilson(0,0)[1])

    def test_fit_is_separate_and_holdout_passes(self):
        calibration = read(HERE/"calibration.json")
        original = read(DEPLOYMENT)
        candidate = read(HERE/"deployment.json")
        fitted = make_map(calibration["calibration"]["A01"]["per_bin"])
        self.assertEqual(candidate["qualification"]["A01"]["mapping"],fitted)
        original["qualification"]["A01"]["mapping"] = fitted
        self.assertEqual(candidate,original)
        self.assertEqual(calibration["protocol_sha256"],
                         hashlib.sha256((HERE/"PROTOCOL.md").read_bytes()).hexdigest())
        self.assertTrue(calibration["qualified"])
        for split in ("calibration","holdout"):
            m = calibration[split]["A01"]
            self.assertEqual(m["counts"],{"present":96,"absent":96,"hidden":96})
            self.assertTrue(pass_split(m))
            self.assertEqual(m["per_bin"][5]["n"],96)
            self.assertEqual(m["per_bin"][5]["correct"],96)
            self.assertEqual(m["issued"],96)

    def test_issued_candidate_and_no_forecast_publication(self):
        r = read(HERE/"admission.json")
        self.assertEqual(r["a01"]["status"],"issue")
        self.assertEqual(r["t08"]["decision"]["path"]["end_m"],[10,0,0])
        self.assertIsNotNone(r["t08"]["decision"]["association"])
        self.assertEqual(r["t08"]["admission"]["reason"],"missing_forecast")
        self.assertIsNone(r["forecast_arrival_ns"])
        for mode in ("disabled","missing","invalid"):
            self.assertTrue(r["t54"][mode]["baseline_byte_parity"])
        self.assertEqual(read(HERE/"evaluation.json")["evaluated_regimes"],0)
