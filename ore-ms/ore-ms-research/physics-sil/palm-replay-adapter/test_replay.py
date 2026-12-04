"""Regression checks with OpenUSD only. Kit is never imported."""
from copy import deepcopy
import json
from pathlib import Path
import tempfile
import unittest

from pxr import Gf, Sdf, Usd, UsdGeom

from audit import audit
from contract import ROOT, Rejected, read_fixture, reference
from observer import observe
from run import Bracket, controls, offline
from verifier import approve
from writer import attach

HERE = Path(__file__).resolve().parent
FIXTURE_PATH = HERE.parent / "palm-replay-readiness/fixture.json"


class ReplayTest(unittest.TestCase):
    def setUp(self):
        self.fixture = read_fixture(FIXTURE_PATH)
        self.stage = Usd.Stage.Open(str(HERE / "stage.usda"))
        self.stage.SetInterpolationType(Usd.InterpolationTypeHeld)

    def test_offline_end_to_end_and_isolation(self):
        with tempfile.TemporaryDirectory() as path:
            result = Path(path) / "trace.json"
            offline(result, FIXTURE_PATH)
            trace = json.loads(result.read_bytes())
            self.assertEqual(audit(trace, self.fixture)["node_words"], 72)
            self.assertEqual(self.stage.GetSessionLayer().subLayerPaths, [])
            changed = deepcopy(trace)
            changed["attempts"][1]["release_ns"] = 0
            with self.assertRaises(ValueError):
                audit(changed, self.fixture)
            changed = deepcopy(trace)
            changed["attempts"][0]["receipt"]["payload_hex"] = "00"
            with self.assertRaises(ValueError):
                audit(changed, self.fixture)

    def test_positive_transport_and_wrong_layer(self):
        for ordinal in range(3):
            with self.subTest(ordinal=ordinal):
                layer = attach(self.stage, reference(self.fixture, ordinal))
                observed = observe(self.stage)
                packet = approve(observed, self.fixture, ordinal, layer.identifier)
                self.assertEqual(json.loads(packet)["header"]["ordinal"], ordinal)
                with self.assertRaisesRegex(Rejected, "attachment_identity"):
                    approve(observed, self.fixture, ordinal, "unattached")

    def test_all_field_faults(self):
        for name, candidate, reason in controls(self.fixture):
            with self.subTest(name=name):
                layer = attach(self.stage, candidate)
                with self.assertRaisesRegex(Rejected, reason):
                    approve(observe(self.stage), self.fixture, 1, layer.identifier)

    def test_missing_exact_key_rejects_held_value(self):
        layer = attach(self.stage, reference(self.fixture, 1))
        attr = self.stage.GetPrimAtPath(f"{ROOT}/w_yz").GetAttribute("palm:values")
        with Usd.EditContext(self.stage, layer):
            attr.Set(attr.Get(1), 0)
            attr.ClearAtTime(1)
        self.assertIsNotNone(attr.Get(1))
        with self.assertRaisesRegex(Rejected, "exact_sample"):
            observe(self.stage)

    def test_stronger_composition_override_rejected(self):
        layer = attach(self.stage, reference(self.fixture, 1))
        attr = self.stage.GetPrimAtPath(f"{ROOT}/w_yz").GetAttribute("palm:values")
        with Usd.EditContext(self.stage, self.stage.GetSessionLayer()):
            attr.Set(attr.Get(1), 1)
        with self.assertRaisesRegex(Rejected, "effective_layer"):
            observe(self.stage)
        self.assertIsNotNone(layer)

    def test_transform_timestamp_and_stage_units(self):
        layer = attach(self.stage, reference(self.fixture, 1))
        with Usd.EditContext(self.stage, layer):
            UsdGeom.Xformable(self.stage.GetPrimAtPath(f"{ROOT}/u_yz")).AddTranslateOp().Set(Gf.Vec3d(0.01, 0, 0))
        with self.assertRaisesRegex(Rejected, "coordinates"):
            approve(observe(self.stage), self.fixture, 1, layer.identifier)
        layer = attach(self.stage, reference(self.fixture, 1))
        with Usd.EditContext(self.stage, layer):
            self.stage.GetPrimAtPath(ROOT).GetAttribute("palm:time_s").Set(180.0, 1)
        with self.assertRaisesRegex(Rejected, "source_identity"):
            approve(observe(self.stage), self.fixture, 1, layer.identifier)
        with Usd.EditContext(self.stage, self.stage.GetSessionLayer()):
            UsdGeom.SetStageMetersPerUnit(self.stage, 0.01)
        with self.assertRaisesRegex(Rejected, "stage_units"):
            observe(self.stage)

    def test_binary_type_and_field_provenance(self):
        candidate = reference(self.fixture, 1)
        candidate["fields"]["w_yz"]["archive_sha256"] = "0" * 64
        layer = attach(self.stage, candidate)
        with self.assertRaisesRegex(Rejected, "field_identity"):
            approve(observe(self.stage), self.fixture, 1, layer.identifier)
        with Usd.EditContext(self.stage, layer):
            prim = self.stage.GetPrimAtPath(f"{ROOT}/w_yz")
            prim.RemoveProperty("palm:values")
            prim.CreateAttribute("palm:values", Sdf.ValueTypeNames.DoubleArray).Set([0.] * 6, 1)
        with self.assertRaisesRegex(Rejected, "attribute_schema"):
            observe(self.stage)

    def test_missing_or_duplicate_kit_event(self):
        for events in ([], [0, 0]):
            emitted = []
            tick = iter((7, 8))
            bracket = Bracket(lambda: next(tick), lambda: emitted.extend(events), emitted)
            with self.assertRaisesRegex(RuntimeError, "invalid Kit"):
                bracket.complete(0)


if __name__ == "__main__":
    unittest.main()
