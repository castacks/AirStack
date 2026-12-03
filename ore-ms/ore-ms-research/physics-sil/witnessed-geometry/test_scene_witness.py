from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

from pxr import Gf, Usd, UsdPhysics, UsdRender

from scene_witness import CAMERA, TARGET, SceneWitness, require_scene


class SceneWitnessTests(unittest.TestCase):
    def setUp(self):
        self.source = Path(__file__).resolve().parents[1] / "fresh-geometry/stage.usda"
        self.folder = Path(self.enterContext(TemporaryDirectory()))
        self.witness = SceneWitness(self.source)
        self.stage = Usd.Stage.Open(str(self.source))
        self.stage.SetTimeCodesPerSecond(10)
        UsdPhysics.Scene.Define(self.stage, "/physicsScene")
        UsdRender.Product.Define(self.stage, "/Render/Product")
        self.stage.SetEditTarget(Usd.EditTarget(self.stage.GetSessionLayer()))

    def record(self, label, distance):
        return self.witness.record(self.stage, self.folder, label, distance)

    def test_frozen_transitions_admit_explained_root_fields(self):
        translate = self.stage.GetPrimAtPath(TARGET).GetAttribute("xformOp:translate")
        for distance in (5, 15, 5):
            translate.Set(Gf.Vec3d(0, distance - 15, 0))
            before, after = (self.record(phase, distance) for phase in ("before", "after"))
            self.assertIn("timeCodesPerSecond", before["root_differences"]["/"]["runtime"])
            require_scene(before, after)

    def test_effective_camera_override_is_rejected(self):
        self.stage.GetPrimAtPath(CAMERA).GetAttribute("focalLength").Set(21)
        with self.assertRaisesRegex(ValueError, "effective World"):
            require_scene(self.record("before", 15))
        self.assertTrue((self.folder / "session-before.usda").is_file())

    def test_unexpected_root_metadata_is_rejected_and_recorded(self):
        self.stage.GetRootLayer().documentation = "unexpected root opinion"
        report = self.record("before", 15)
        self.assertIn("documentation", report["root_differences"]["/"]["runtime"])
        with self.assertRaisesRegex(ValueError, "unexplained stage metadata"):
            require_scene(report)

    def test_root_change_during_bracket_is_rejected(self):
        before = self.record("before", 15)
        with Usd.EditContext(self.stage, self.stage.GetRootLayer()):
            UsdRender.Product.Define(self.stage, "/Render/Additional")
        after = self.record("after", 15)
        with self.assertRaisesRegex(ValueError, "runtime root changed within"):
            require_scene(before, after)


if __name__ == "__main__":
    unittest.main()
