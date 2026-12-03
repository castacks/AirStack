"""Standalone OpenUSD regressions for the staged T24 witness."""

from pathlib import Path
import shutil
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import Mock

from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics, UsdRender

from scene_witness import CAMERA, TARGET, SceneWitness, layer_fields, require_scene


class TraversalTests(unittest.TestCase):
    def test_relationship_targets_and_connection_targets_are_retained(self):
        stage = Usd.Stage.CreateInMemory()
        product = UsdRender.Product.Define(stage, "/Product")
        product.GetCameraRel().SetTargets([Sdf.Path(CAMERA)])
        primitive = stage.DefinePrim("/Node")
        attr = primitive.CreateAttribute("input", Sdf.ValueTypeNames.Float)
        attr.SetConnections([Sdf.Path("/Controller.output")])
        layer = stage.GetRootLayer()
        fields = layer_fields(layer)
        self.assertEqual(fields, layer_fields(layer))
        self.assertEqual(list(fields), sorted(fields))
        self.assertEqual(fields[f"/Product.camera[{CAMERA}]"],
                         {"owner": "/Product.camera", "field": "targetPaths", "target": CAMERA})
        self.assertEqual(fields["/Node.input[/Controller.output]"],
                         {"owner": "/Node.input", "field": "connectionPaths", "target": "/Controller.output"})
        self.assertIn(CAMERA, fields["/Product.camera"]["targetPaths"])
        self.assertIn("/Controller.output", fields["/Node.input"]["connectionPaths"])

    def test_unwrapped_non_target_cannot_disappear_from_report(self):
        layer = Mock()
        layer.Traverse.side_effect = lambda root, visit: visit(Sdf.Path("/Unknown"))
        layer.GetObjectAtPath.return_value = None
        with self.assertRaisesRegex(ValueError, "unwrapped non-target path: /Unknown"):
            layer_fields(layer)

    def test_target_without_supported_owner_is_rejected(self):
        layer = Mock()
        layer.Traverse.side_effect = lambda root, visit: visit(Sdf.Path("/Unknown.link[/Target]"))
        layer.GetObjectAtPath.return_value = None
        layer.GetPropertyAtPath.return_value = None
        with self.assertRaisesRegex(ValueError, "no supported owning property spec"):
            layer_fields(layer)


class MeasurementStateTests(unittest.TestCase):
    def setUp(self):
        self.scratch = Path(self.enterContext(TemporaryDirectory()))
        frozen = Path(__file__).resolve().parents[1] / "fresh-geometry/stage.usda"
        self.source = self.scratch / "stage.usda"
        shutil.copyfile(frozen, self.source)
        self.witness = SceneWitness(self.source)
        self.stage = Usd.Stage.Open(str(self.source))
        self.stage.SetTimeCodesPerSecond(10)
        UsdPhysics.Scene.Define(self.stage, "/physicsScene")
        self.product = UsdRender.Product.Define(self.stage, "/Render/Product")
        self.product.GetCameraRel().SetTargets([Sdf.Path(CAMERA)])
        self.stage.SetEditTarget(Usd.EditTarget(self.stage.GetSessionLayer()))

    def record(self, label="before", distance=15):
        return self.witness.record(self.stage, self.scratch, label, distance)

    def test_all_three_frozen_geometry_states_with_product_relationships(self):
        target = self.stage.GetPrimAtPath(TARGET)
        for distance in (5, 15, 5):
            with self.subTest(distance=distance):
                target.GetAttribute("xformOp:translate").Set(Gf.Vec3d(0, distance - 15, 0))
                before = self.record(distance=distance)
                self.assertIn(f"/Render/Product.camera[{CAMERA}]", before["root_differences"])
                require_scene(before, self.record("after", distance))

    def test_camera_pose_override(self):
        self.stage.GetPrimAtPath(CAMERA).GetAttribute("xformOp:translate").Set(Gf.Vec3d(0, 0, 2))
        with self.assertRaisesRegex(ValueError, "effective World"):
            require_scene(self.record())

    def test_wrong_target_pose(self):
        self.stage.GetPrimAtPath(TARGET).GetAttribute("xformOp:translate").Set(Gf.Vec3d(0, 1, 0))
        with self.assertRaisesRegex(ValueError, "effective World"):
            require_scene(self.record())

    def test_mesh_geometry_override(self):
        points = UsdGeom.Mesh.Get(self.stage, TARGET).GetPointsAttr()
        vertices = list(points.Get())
        vertices[0] = Gf.Vec3f(-3, 15, -1)
        points.Set(vertices)
        with self.assertRaisesRegex(ValueError, "effective World"):
            require_scene(self.record())

    def test_camera_relation_edit_changes_root_within_bracket(self):
        before = self.record()
        with Usd.EditContext(self.stage, self.stage.GetRootLayer()):
            self.product.GetCameraRel().SetTargets([Sdf.Path("/OtherCamera")])
        after = self.record("after")
        self.assertIn("/Render/Product.camera[/OtherCamera]", after["root_differences"])
        with self.assertRaisesRegex(ValueError, "runtime root changed within"):
            require_scene(before, after)

    def test_archived_playback_bounds_are_not_implicitly_admitted(self):
        self.stage.GetRootLayer().startTimeCode = -1
        self.stage.GetRootLayer().endTimeCode = 0
        state = self.record()
        self.assertIn("startTimeCode", state["root_differences"]["/"]["runtime"])
        with self.assertRaisesRegex(ValueError, "unexplained stage metadata change"):
            require_scene(state)


if __name__ == "__main__":
    unittest.main()
