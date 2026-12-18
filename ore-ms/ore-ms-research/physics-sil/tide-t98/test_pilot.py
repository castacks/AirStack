import json
import unittest

import numpy as np

from pilot_eval import HERE,quality,sha


class PilotReceipt(unittest.TestCase):
    def test_scores_and_inventory(self):
        result=json.loads((HERE/"pilot-results.json").read_text())
        self.assertEqual(result["protocol_sha256"],sha(HERE/"PILOT_PROTOCOL.md"))
        inventory=json.loads((HERE/"pilot-integrity.json").read_text())["members"]
        self.assertEqual(len(inventory),151)
        for mode,n in (("rgb",19),("thr",6)):
            record=result["modes"][mode]
            self.assertEqual(len(record["frames"]),20)
            self.assertEqual(len(record["intervals"]),19)
            self.assertEqual(sum(r["status"]=="estimated" for r in record["intervals"]),n)
            for item in record["intervals"]:
                if item["status"]=="estimated":
                    self.assertGreaterEqual(item["inliers"],8)
                    self.assertEqual(len(item["depth_sha256"]),64)
                    self.assertTrue(np.isfinite(item["nominal_rotation_error_deg"]))

    def test_linear_gradient(self):
        trace,small=quality(np.tile(np.arange(30,dtype=np.uint8),(30,1)))
        self.assertGreater(trace,0.)
        self.assertAlmostEqual(small,0.)


if __name__=="__main__":
    unittest.main()
