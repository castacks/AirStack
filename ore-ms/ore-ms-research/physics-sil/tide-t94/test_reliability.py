"""Check the predeclared roster, records, and paired proper scores."""
import hashlib
import json
import unittest

import numpy as np

from optics import DT, HERE, RGB
from reliability import ece, features, joint, score
from study94 import roster


def read(name):
    return json.loads((HERE/name).read_bytes())


class ReliabilityTest(unittest.TestCase):
    def test_predeclared_slots_and_bounds(self):
        slots=[roster(9410000,8),roster(9420000,4),roster(9430000,8)]
        self.assertEqual([len(r) for r in slots],[162,90,162])
        ids={seed for cohort in slots for seed,_,_,_ in cohort}
        self.assertEqual(len(ids),414)
        self.assertEqual(len({x+d for x in ids for d in (0,100000,200000,300000)}),1656)
        for name,cohort in zip(("development","calibration","holdout"),slots,strict=True):
            generated=read(f"{name}-records.json")
            for r,(seed,rgb,lwir,g) in zip(generated,cohort,strict=True):
                self.assertEqual((r["id"],r["rgb_level"],r["lwir_level"],r["geometry"]),(seed,rgb,lwir,g))
                self.assertTrue(RGB[rgb][0]<=r["rgb_background_reflectance"]<=RGB[rgb][1])
                self.assertTrue(DT[lwir][0]<=r["lwir_target_minus_background_K"]<=DT[lwir][1])

    def test_feature_and_joint_calculations(self):
        np.testing.assert_equal(features(.1,-.2,1),[1,.1,-.2,1,.1])
        outcomes=[{"future":[{"correct":k},{"correct":k}]} for k in (0,1)]
        paired=joint(outcomes)
        self.assertEqual(paired["counts_rgb_rows_lwir_columns"],[[1,0],[0,1]])
        self.assertEqual(paired["phi"],1)
        self.assertAlmostEqual(ece(np.array([.1,.9]),np.array([0,1]))[0],.1)

    def test_receipt_holdout_score(self):
        r=read("results.json")
        self.assertEqual(r["protocol_sha256"],hashlib.sha256((HERE/"PROTOCOL.md").read_bytes()).hexdigest())
        self.assertTrue(all(x<.30 for x in r["preflight_max_tau_at_burden_one"].values()))
        holdout=[x for x in read("holdout-records.json") if x["geometry"] in ("full","partial")]
        for i,key in enumerate(("RGB","LWIR")):
            if not r["qualified_modalities"][key]:
                continue
            p=np.array([x["predictions"][key]["R2"] for x in holdout])
            y=np.array([x["future"][i]["correct"] for x in holdout],dtype=int)
            out=score(p,y)[0]
            self.assertEqual(out,r["holdout"][key]["scores"]["R2"])
            self.assertGreater(out["events"],0)
            self.assertLess(out["events"],out["n"])
