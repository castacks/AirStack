import json
import unittest

import numpy as np

import study95 as s
from summarize import summarize


class ReplicationTest(unittest.TestCase):
    def test_frozen_solver_and_roster(self):
        s.verify_roster()
        beta, checks = s.verify_freeze()
        self.assertEqual(beta.shape, (2,5))
        self.assertTrue(all(c["gradient_inf"] < 1e-6 for c in checks.values()))
        rows = s.roster()
        self.assertEqual([sum(g == kind for _,g in rows) for kind in s.GEOMETRIES], [96,96])
        t95 = {seed+offset for seed,_ in rows for offset in (0,100000,200000,300000)}
        self.assertEqual(len(t95), 4*len(rows))
        t94 = {r["id"]+offset for split in ("development","calibration","holdout")
               for r in s.read(s.T94/f"{split}-records.json")
               for offset in (0,100000,200000,300000)}
        self.assertFalse(t95 & t94)

    def test_crps_matches_direct_pair_definition(self):
        draws = np.array([[0., 1., 3.], [1., 1., 1.]])
        truth = 2.
        expected = np.abs(draws-truth).mean(axis=-1)-.5*np.abs(
            draws[:,:,None]-draws[:,None,:]).mean(axis=(1,2))
        np.testing.assert_allclose(s.crps(draws, truth), expected)

    def test_paired_receipt_and_scoring(self):
        report = s.read(s.HERE/"results.json")
        rows = [json.loads(line) for line in (s.HERE/"paired-results.jsonl").read_text().splitlines()]
        self.assertEqual([(r["id"], r["geometry"]) for r in rows], s.roster())
        self.assertEqual(report["protocol_sha256"], s.digest(s.HERE/"PROTOCOL.md"))
        self.assertEqual(report["solver_sha256"], s.digest(s.T94/"reliability.py"))
        self.assertEqual(report["freeze_sha256"], s.digest(s.HERE/"FROZEN_SHA256SUMS.txt"))
        self.assertLessEqual(max(report["preflight_max_tau"].values()), .30)
        beta = np.asarray(report["beta"])
        for row in rows:
            self.assertEqual(row["horizon_s"], s.HORIZON)
            self.assertTrue(.41 <= row["rho"] <= .48 and 1.65 <= row["delta_K"] <= 2.45)
            samples = np.asarray(row["burden_samples"])
            self.assertEqual(samples.shape, (3,128))
            self.assertTrue(np.all((samples >= 0) & (samples <= 1)))
            scene = s.optics.materials(row["rho"], row["delta_K"])
            contrast, _ = s.optics.contrast(scene, samples)
            for i in range(2):
                lim = s.optics.LIMITS[i]
                x = s.features(contrast[...,i]/lim-1, row["issue_roi"][i]/lim-1,
                               row["geometry"]=="partial")
                np.testing.assert_allclose(row["predictions"][i], s.expit(x @ beta[i]).mean(axis=-1),
                                           rtol=0, atol=1e-14)
            np.testing.assert_allclose(row["transfer"]["burden"]["crps"],
                                       s.crps(samples, row["transfer"]["burden"]["latent"]))
        for row in (rows[0], rows[len(rows)//2]):
            issue = s.TEMPLATE | {"id": f"t95-{row['id']}", "codes": row["issue_codes"]}
            post = s.optics.condition(issue)
            np.testing.assert_array_equal(row["burden_samples"],
                                          [post["prior_burden_samples"][1],
                                           post["burden_samples"][0], post["burden_samples"][1]])
            scene = s.optics.materials(row["rho"], row["delta_K"])
            draws = s.project(row["geometry"], scene, np.asarray(row["burden_samples"]))
            for name, samples in draws.items():
                measure = row["transfer"][name]
                np.testing.assert_allclose(samples.mean(axis=-1), measure["mean"])
                np.testing.assert_allclose(s.crps(samples, measure["observed"]), measure["crps"])
        for name, value in summarize(rows).items():
            self.assertEqual(report[name], value)


if __name__ == "__main__":
    unittest.main()
