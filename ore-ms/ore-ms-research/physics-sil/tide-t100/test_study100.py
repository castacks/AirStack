"""Checks for temporal gating, image identity and the forecast receipt."""
import json
import unittest

import numpy as np

from model import HERE,Transport,blend,prior,roster,srgb_decode,srgb_encode
from study100 import forecast,predicted


class EvaluationTest(unittest.TestCase):
    def test_encoding_and_invalid_identity(self):
        ramp=np.arange(256)/255
        np.testing.assert_allclose(srgb_encode(srgb_decode(ramp)),ramp,atol=1e-14)
        image=np.array([[[20,80,120],[255,17,189]]],dtype=np.uint8)
        mask=np.array([[True,False]])
        for encoding in ("RGB-E0","RGB-E1"):
            np.testing.assert_array_equal(blend(image,np.ones((1,4)),mask,encoding),image)
            changed=blend(image,np.full((1,4),.5),mask,encoding)
            np.testing.assert_array_equal(changed[~mask],image[~mask])
            self.assertTrue((changed[0,0]>image[0,0]).all())
        thermal=np.array([[4096,56001]],dtype=np.uint16)
        np.testing.assert_array_equal(blend(thermal,np.ones((1,4)),mask,"LWIR-E0"),thermal)
        self.assertEqual(blend(thermal,np.full((1,4),.5),mask,"LWIR-E0")[0,1],56001)

    def test_optical_domain_and_lookup(self):
        transport=Transport(.0113)
        for x in (0.,1.23,17.89,25.):
            np.testing.assert_allclose(transport.evaluate(x),
                                       prior.transmissions(x,1.,.0113),rtol=0,atol=1e-8)
        with self.assertRaises(ValueError):
            transport.evaluate(30.)

    def test_issue_only_and_crps(self):
        state=(.1,.2,.3,.4,.5)
        draws=forecast(state,0.,.25,401)
        np.testing.assert_array_equal(draws,forecast(state,0.,.25,401))
        score=predicted([.1,.2],draws,np.ones(66),draws[0],1.,[.1,.2])
        self.assertAlmostEqual(score["gradient_energy"]["crps"][2],0.0,places=14)

    def test_frozen_timing_and_output(self):
        report=json.loads((HERE/"results.json").read_text())
        self.assertEqual(report["protocol_sha256"],prior.sha(HERE/"PROTOCOL.md"))
        self.assertLess(report["joint_recorded_stems"],4)
        self.assertFalse(report["decision_run"])
        for row in report["domain"]:
            self.assertEqual(row["accepted"],row["max_spectral_tau"]<=.30)
        for modes in report["timing"].values():
            for group in modes.values():
                self.assertEqual(group["recorded_pairs"],
                                 group["eligible"]+group["excluded_missing_admitted_depth"])
                self.assertEqual(len(group["pairs"]),min(6,group["eligible"]))
        geometry=[json.loads(line) for line in (HERE/"geometry-pairs.jsonl").read_text().splitlines()]
        self.assertEqual(len(geometry),report["geometry_endpoint_count"])


if __name__=="__main__":
    unittest.main()
