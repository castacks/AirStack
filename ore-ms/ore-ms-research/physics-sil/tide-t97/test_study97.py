import hashlib
import json
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

import numpy as np

import audit
import study97 as study
from coating import information


class QualificationTest(unittest.TestCase):
    def test_frozen_reference_audit(self):
        saved=json.loads((study.HERE/"gate-a.json").read_text())
        self.assertEqual(audit.run(),saved)
        self.assertEqual(sum(saved["audited_tracks"].values()),20428)

    def test_image_information_units(self):
        image=np.tile(np.arange(30,dtype=np.uint8),(30,1))
        score=information(image)
        np.testing.assert_allclose(score[7:-7,7:-7,0],(1/255)**2)
        np.testing.assert_allclose(score[7:-7,7:-7,1],0,atol=1e-20)

    def test_gate_selection_and_saved_receipt(self):
        report=json.loads((study.HERE/"results.json").read_text())
        rows=json.loads((study.HERE/"gate-b.json").read_text())
        self.assertEqual([row["id"] for row in rows],list(study.B))
        self.assertEqual(report["protocol_sha256"],
                         hashlib.sha256((study.HERE/"PROTOCOL.md").read_bytes()).hexdigest())
        self.assertLessEqual(max(report["max_tau_by_geometry"].values()),.30)
        for mode in study.MODES:
            counts=[sum(study.passes(row["modes"][mode]) for row in rows[i::2]) for i in range(2)]
            self.assertEqual(report["qualification"][mode]["passed_by_sign"],counts)
            self.assertEqual(report["qualification"][mode]["qualified"],min(counts)>=3 and sum(counts)>=7)
        if report["disposition"]=="D":
            self.assertEqual(report["atmospheric_histories"],0)
            self.assertFalse((study.HERE/"paired-results.jsonl").exists())
        else:
            paired=[json.loads(line) for line in (study.HERE/"paired-results.jsonl").read_text().splitlines()]
            self.assertEqual([row["id"] for row in paired],list(study.C))
            self.assertEqual(len(paired),report["atmospheric_histories"])

    def test_failed_gate_prevents_conditional_execution(self):
        with tempfile.TemporaryDirectory() as tmp, patch.object(study,"checks",return_value={}), \
                patch.object(study,"run_scene",return_value={m:{"pose":None} for m in study.MODES}), \
                patch.object(study,"atmosphere",side_effect=AssertionError("Gate C launched")):
            out=Path(tmp)/"out"
            study.main(out)
            self.assertEqual(json.loads((out/"results.json").read_text())["disposition"],"D")


if __name__=="__main__":
    unittest.main()
