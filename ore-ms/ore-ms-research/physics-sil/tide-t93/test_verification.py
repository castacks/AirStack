"""Recheck the committed T08 receipt, gate decisions, and paired result invariants."""
import hashlib
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

HERE = Path(__file__).resolve().parent
T08 = HERE.parent/"predictive-interface/contract.py"


def read(name):
    return json.loads((HERE/name).read_bytes())


def encode(value):
    return json.dumps(value,sort_keys=True,separators=(",",":"),allow_nan=False).encode()


class VerificationTest(unittest.TestCase):
    def test_exact_primary_forecast_and_admission(self):
        authorization = read("authorization.json")
        record = read("admission.json")
        primary = record["primary"]
        self.assertEqual(record["protocol_sha256"],hashlib.sha256((HERE/"PROTOCOL.md").read_bytes()).hexdigest())
        for path,digest in authorization["producer_manifest"].items():
            self.assertEqual(hashlib.sha256((HERE.parents[1]/path).read_bytes()).hexdigest(),digest)
        for key,source in (("model_sha256","producer_manifest"),("config_sha256","mapping_and_support")):
            self.assertEqual(authorization["policy"][key],hashlib.sha256(encode(authorization[source])).hexdigest())
        self.assertEqual(primary["p0_row"]["status"],"issue")
        self.assertEqual(primary["decision"]["path"]["end_m"],[10,0,0])
        self.assertEqual(primary["decision"]["arrival"]["forecast_sha256"],
                         hashlib.sha256(encode(primary["forecast"])).hexdigest())
        times = primary["software_times"]
        self.assertLessEqual(times["producer_monotonic_ns"],times["receiver_monotonic_ns"])
        self.assertLess(times["receiver_monotonic_ns"],times["observation_generated_after_monotonic_ns"])
        self.assertLess(primary["decision"]["arrival"]["received_ns"],primary["decision"]["observation"]["start_ns"])
        with tempfile.TemporaryDirectory() as directory:
            paths = [Path(directory)/str(i) for i in range(3)]
            for path,value in zip(paths,(authorization["policy"],primary["decision"],primary["forecast"]),strict=True):
                path.write_bytes(encode(value))
            proc = subprocess.run([sys.executable,"-B",str(T08),*map(str,paths)],check=True,capture_output=True)
            self.assertEqual(json.loads(proc.stdout),primary["admission"])
        self.assertEqual(primary["admission"]["status"],"ADMITTED")
        self.assertEqual(primary["t54"]["action"],"retained")

    def test_fail_closed_controls(self):
        controls = read("admission.json")["controls"]
        for name in ("nominal","wrong_producer","wrong_mapping","wrong_path","missing","late","disabled"):
            self.assertTrue(controls[name]["t54"]["byte_parity"])
        self.assertEqual(controls["nominal"]["admission"]["reason"],"forecast_producer")
        self.assertEqual(controls["wrong_path"]["admission"]["reason"],"forecast_path")
        self.assertEqual(controls["late"]["admission"]["reason"],"arrival_not_before_target_exposure")

    def test_roster_optical_domain_and_ceiling(self):
        result=read("evaluation.json")
        self.assertEqual(len(result["strata"]),8)
        self.assertEqual(sum(r["planned_histories"] for r in result["strata"].values()),96)
        self.assertEqual(result["overall_histories"]["n"],48)
        self.assertEqual(result["overall_electronic_controls"]["n"],16)
        for key,row in result["strata"].items():
            if key.endswith(("heavy","moderate")):
                self.assertGreater(row["optical_preflight"]["max_spectral_tau"],.3)
                self.assertIsNone(row["independent_history_results"])
        history=result["overall_histories"]
        anchor=result["overall_electronic_controls"]
        self.assertIsNone(history["p0"]["selective_risk"])
        self.assertEqual(anchor["p0"],anchor["p1"])
        self.assertEqual(anchor["vetoes"],{"correct":0,"incorrect":0})
        self.assertEqual(anchor["p0"]["issued"],8)
        self.assertEqual(anchor["p0"]["incorrect"],0)
        self.assertEqual(result["disposition"],"C")
