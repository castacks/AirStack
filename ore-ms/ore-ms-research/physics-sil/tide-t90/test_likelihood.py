"""Focused regression checks for encoded bins, guarded inputs and the receipts."""
import hashlib
import json
import math
import unittest

import numpy as np

from conditioning import SUPPORT, issue_disposition, update
from likelihood import HERE, TOP, normal_bin_log, rgb_log_mass


class CandidateTest(unittest.TestCase):
    def test_gaussian_bin_and_remote_tails(self):
        self.assertAlmostEqual(math.exp(normal_bin_log(-1.,1.,0.,1.)),math.erf(1/math.sqrt(2)))
        self.assertEqual(normal_bin_log(100.,100.01,0.,1.),normal_bin_log(-100.01,-100.,0.,1.))
        self.assertAlmostEqual(float(rgb_log_mass(-np.inf,0.,0.)),math.log(.5))

    def test_strict_issue_and_rail_fallback(self):
        record = json.loads((HERE/"issue.json").read_bytes())
        self.assertEqual(issue_disposition(record),("eligible",""))
        self.assertEqual(issue_disposition(record | {"codes":[0,TOP,None,0]})[0],"prior_fallback")
        self.assertEqual(issue_disposition(record | {"truth":.5})[0],"abstain")
        self.assertEqual(issue_disposition(record | {"support":SUPPORT | {"end_m":[4,0,0]}})[0],"abstain")
        self.assertEqual(issue_disposition(record | {"available_ns":record["cutoff_ns"]+1})[0],"abstain")
        self.assertEqual(update([float("nan")],[])[-1],"noninformative_likelihood")

    def test_receipt_integrity_and_downstream_boundary(self):
        record = json.loads((HERE/"receipt.json").read_bytes())
        posterior = (HERE/"posterior.json").read_bytes()
        self.assertEqual(record["posterior_sha256"],hashlib.sha256(posterior).hexdigest())
        self.assertEqual(record["protocol_sha256"],
                         hashlib.sha256((HERE/"PROTOCOL.md").read_bytes()).hexdigest())
        posterior = json.loads(posterior)
        self.assertEqual(posterior["status"],"conditioned")
        self.assertGreater(posterior["conditioning_ess"],24)
        self.assertAlmostEqual(math.fsum(posterior["mass"]),1)
        self.assertEqual([len(x) for x in posterior["burden_samples"]],[128]*5)
        self.assertIsNone(record["candidate"])
        self.assertIsNone(record["forecast_arrival"])
        self.assertEqual(record["m09"]["flags"],"domain_unknown")
