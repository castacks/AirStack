"""Exercise the adapter's admissions, frozen scoring calls and leakage boundary."""
from contextlib import ExitStack
from dataclasses import replace
import json
from pathlib import Path
import tarfile
import tempfile
import unittest
from unittest.mock import patch

import numpy as np

from eligibility import frozen, score, sealed_roster, verify_frozen_scorer
from guards import Abort, CHECKPOINTS, sha

CHECKS = dict.fromkeys(("D1_D4","finite","cadence","resolution","balances","A2_A4","witnesses"),True)
MEASURED = {"pressure":{"poisson":0.,"gradient":0.}}


class EligibilityTests(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root=Path(tmp.name)
        self.qual = dict(schema="T78-qualification-v1",layer_a="PASS",checks=CHECKS,
                        result=dict(stationarity=True,a2_percent=100.),
                        reference=dict(t=60.,turnover=2.),
                        witnesses={str(j):MEASURED for j in CHECKPOINTS})
        self.opp = [(dict(step=j+12000,t=60.+.1*j,kinetic=1.,half_variance=1.),
                     dict(file=f"frame{j:04}.pt")) for j in range(1201)]

    def write(self, name, data):
        path = self.root/name
        path.write_text(json.dumps(data))
        return path

    def test_numerical_invalid_withholds_scoring_before_scalar_reads(self):
        self.write("qualification.json",self.qual|dict(layer_a="FAIL"))
        with patch.object(frozen,"load_lines") as loader, self.assertRaisesRegex(Abort,"numerical"):
            score(self.root,self.root/"out")
        loader.assert_not_called()

    def test_incomplete_roster_withholds_scoring_before_scalar_reads(self):
        self.write("qualification.json",self.qual)
        with patch.object(frozen,"load_lines") as loader, patch.object(
                frozen,"roster",return_value=(self.qual,self.opp[:-1])), self.assertRaisesRegex(Abort,"incomplete"):
            score(self.root,self.root/"out")
        loader.assert_not_called()

    def test_serialized_roster_verifies_payloads_and_archive_receipt(self):
        remote = "ore_ms:ore-ms/ore-ms-research/T78-Fixture"
        self.write("qualification.json",self.qual)
        self.write("launch.json",dict(release=dict(archive_remote=remote)))
        for name in ("initial.json","equilibration.json","spectra-blocks.json"):
            self.write(name,{})
        self.write("witness000000.json",MEASURED["pressure"])
        for row,event in self.opp:
            path = self.write(event["file"],{"t":row["t"]})
            event["sha256"] = sha(path)
        for j in CHECKPOINTS:
            row,_ = self.opp[j]
            step = row["step"]
            path = self.write(f"checkpoint{step:04}.pt",row)
            path.with_suffix(".sha256").write_text(sha(path)+"\n")
            self.write(f"witness{step:06}.json",dict(t=row["t"],step=step,values=MEASURED))
        j0 = "checkpoint12000.pt"
        digest = sha(self.root/j0)
        self.write("t0-receipt.json",dict(stage="J0",step=12000,checkpoint=j0,sha256=digest))
        journal = self.write("step12000.json",{"fixture":True})
        with tarfile.open(self.root/"native-journal.tar.gz","w:gz") as out:
            out.add(journal,arcname=journal.name)
        self.write("t0-durable.json",dict(sha256=digest,files={j0:digest}))
        self.write("terminal-seals.json",dict(schema="T78-terminal-readback-v1",archive=remote+"/terminal",
                   objects={p.name:sha(p) for p in self.root.iterdir() if p.name!=journal.name}))
        with patch.object(frozen,"roster",return_value=(self.qual,self.opp)):
            self.assertEqual(len(sealed_roster(self.root)[1]),1201)
            (self.root/"frame0123.pt").write_bytes(b"corrupt")
            with self.assertRaisesRegex(Abort,"archive seal mismatch"):
                sealed_roster(self.root)

    def scoring_fixture(self,name,expected, *, original=False):
        out = self.root/name
        calls = []
        stored = frozen.zero_shot()
        z = np.array([0,63,128,191])
        y = np.zeros_like(z)
        x = y.copy()

        def load(_run,_opp,ids,slab,_y):
            calls.append(ids.copy())
            if ids[0]==0:
                np.testing.assert_array_equal(ids,np.arange(400))
                np.testing.assert_array_equal(slab,z[:2])
                self.assertFalse((out/"frozen-models.json").exists())
                return np.ones((400,2,256))
            np.testing.assert_array_equal(ids,np.arange(400,1201))
            np.testing.assert_array_equal(slab,z)
            self.assertTrue((out/"frozen-models.json").is_file())
            return np.full((801,4,256),3.)

        fitted = replace(stored,dc=0.)

        def assess(ids,times,lines,z,x,model,k,scalar,infer,dev=None):
            self.assertEqual(infer,expected=="EQUIVALENT")
            np.testing.assert_array_equal(ids,np.arange(400,1201))
            np.testing.assert_allclose(times,ids*.05)
            self.assertEqual((lines[0,0,0],lines[-1,0,0]),(3.,3.))
            self.assertEqual(model,fitted if dev else stored)
            return dict(decision=dict(disposition="PASS" if infer else "INCONCLUSIVE"),
                        first=float(lines[0,0,0]),tau_ratio=model.ratio)

        with ExitStack() as stack:
            for method,value in (("anchors",(z,y,x)),("roster",(self.qual,self.opp))):
                stack.enter_context(patch.object(frozen,method,return_value=value))
            for method,effect in (("load_lines",load),("assess",assess)):
                stack.enter_context(patch.object(frozen,method,side_effect=effect))
            stack.enter_context(patch.object(frozen.Calibration,"fit",return_value=fitted))
            uncertainty=dict(valid=2000)
            stack.enter_context(patch("eligibility.development_uncertainty",return_value=uncertainty))
            stack.enter_context(patch("scoring.development_uncertainty",return_value=uncertainty))
            if original:
                frozen.run_score(self.root,out)
                path=out/"results.json"
            else:
                stack.enter_context(patch("eligibility.sealed_roster",return_value=(self.qual,self.opp)))
                path=score(self.root,out)
        self.assertEqual([len(ids) for ids in calls],[400,801])
        return json.loads(path.read_text())

    def test_stationary_eligible_and_matches_frozen_pipeline(self):
        verify_frozen_scorer()
        result = self.scoring_fixture("t78","EQUIVALENT")
        old = self.scoring_fixture("t76","EQUIVALENT",original=True)
        self.assertTrue(result["qualified_replication"])
        self.assertTrue(old["replicated_both"])
        for key in ("Tier1","Tier2","development_band_fractions"):
            self.assertEqual(result[key],old[key])

    def test_material_drift_admits_descriptive_scoring(self):
        for row,_ in self.opp[800:1200]:
            row["kinetic"]=1.4
        result = self.scoring_fixture("drift","MATERIAL_DRIFT")
        self.assertEqual(result["equilibrium"]["disposition"],"MATERIAL_DRIFT")
        self.assertEqual(result["mode"],"DESCRIPTIVE")
        self.assertFalse(result["qualified_replication"])

    def test_inconclusive_equilibrium_admits_descriptive_scoring(self):
        # Same holdout-half mean, with enough within-half variation for broad intervals.
        for row,_ in self.opp[400:600]+self.opp[800:1000]:
            row["kinetic"]=.6
        for row,_ in self.opp[600:800]+self.opp[1000:1200]:
            row["kinetic"]=1.4
        result = self.scoring_fixture("inconclusive","INCONCLUSIVE")
        self.assertEqual(result["equilibrium"]["disposition"],"INCONCLUSIVE")
        self.assertEqual(result["mode"],"DESCRIPTIVE")
        self.assertFalse(result["qualified_replication"])
