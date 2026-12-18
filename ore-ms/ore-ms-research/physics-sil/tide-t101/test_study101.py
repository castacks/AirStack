"""Verify encoded measurement parity, issue guards and paired output."""
import json
import unittest

import numpy as np

from measurement import (HERE, N, SCALE, channel_mass, infer, native, oracle, path_burden,
                         propagate, simulate, t90)
from model import prior
from study101 import decision


class MeasurementTests(unittest.TestCase):
    def test_nominal_encoded_mass_parity(self):
        code=simulate(.48,100,718,1.)["codes"]
        expected=native.log_mass(code,np.asarray(t90.GRID)*SCALE/native.SCALE)
        actual=sum(channel_mass(i,c,1.) for i,c in enumerate(code) if c not in (0,native.TOP))
        np.testing.assert_array_equal(expected,actual)

    def test_issue_only_and_rail_fallback(self):
        issue=simulate(.48,100,718,1.)
        with self.assertRaises(ValueError):
            infer(issue | {"truth":.48},1.)
        with self.assertRaises(ValueError):
            infer(issue | {"available_ns":101},1.)
        post=infer(issue | {"codes":[0,native.TOP,None,0]},1.)
        self.assertEqual(post.diagnostics["status"],"prior_fallback")
        self.assertEqual(post.diagnostics["issued"]["ess"],2048)
        draws=propagate(post,.4,92)
        self.assertEqual(draws.shape,(3,N))
        np.testing.assert_array_equal(draws,propagate(post,.4,92))

    def test_oracle_rephasing(self):
        state=(.4,-.2,.3,.7,-.5)
        t=.9
        issue,future=oracle(state,t,.5,712)
        np.testing.assert_allclose(issue,path_burden(state,t),rtol=0,atol=1e-15)
        self.assertGreater(float(future.std()),0.)

    def test_saved_concentration_and_paired_causality(self):
        result=json.loads((HERE/"results.json").read_text())
        self.assertEqual(result["protocol_sha256"],prior.sha(HERE/"PROTOCOL.md"))
        self.assertFalse(result["multispectral_decision"])
        self.assertEqual(result["disposition"],decision(result["forecast"])[0])
        issues=[json.loads(line) for line in (HERE/"posterior-issues.jsonl").read_text().splitlines()]
        self.assertEqual(result["issue_rows"],len(issues))
        for item in issues:
            packet=item["issue"]
            self.assertEqual(packet["end_ns"],packet["available_ns"])
            self.assertEqual(packet["cutoff_ns"],packet["available_ns"])
            issued=item["posterior"]["issued"]
            self.assertAlmostEqual(issued["weight_sum"],1.)
            self.assertAlmostEqual(issued["normalized_ess"],issued["ess"]/issued["particles"])
        rows=[json.loads(line) for line in (HERE/"paired-scores.jsonl").read_text().splitlines()]
        self.assertEqual(result["score_rows"],len(rows))
        for a,b in zip(rows[::2],rows[1::2],strict=True):
            self.assertEqual((a["noise"],b["noise"]),("nominal","higher"))
            self.assertEqual(a["target_ns"]-a["issue_ns"],a["elapsed_ns"])
            for key in a["scores"]:
                x,y=(row["scores"][key] for row in (a,b))
                self.assertEqual(x["target"],y["target"])
                self.assertEqual(x["crps"][3],y["crps"][3])


if __name__=="__main__":
    unittest.main()
