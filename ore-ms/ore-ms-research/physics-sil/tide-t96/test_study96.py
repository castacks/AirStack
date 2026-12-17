import json
import unittest

import numpy as np

import fixture as f
import geometric as g
import study96 as s


class GeometryTest(unittest.TestCase):
    def test_frozen_inputs_and_optical_support(self):
        s.checked_inputs()
        self.assertLess(f.preflight(),.30)
        self.assertEqual(len(s.ROSTER),32)
        self.assertEqual(sum(seed%2==0 for seed in s.ROSTER),16)

    def test_flow_direction_mask_and_units(self):
        p=np.array([[2.,3.],[5.,7.]],dtype=np.float32)
        q=p+[[.5,1.25],[-1.5,.75]]
        flow,mask,cov=g.matcher_fields(p,q)
        np.testing.assert_array_equal(flow[0,:,3,2],[.5,1.25])
        np.testing.assert_array_equal(flow[0,:,7,5],[-1.5,.75])
        self.assertTrue(np.isnan(flow[0,:,1,1]).all())
        self.assertEqual(mask.sum(),2)
        self.assertIsNone(cov)
        with self.assertRaises(ValueError):
            g.matcher_fields(p+.1,q)

    def test_exact_coordinates_and_occlusion(self):
        for sign in (-1,1):
            a=np.asarray(f.camera(sign).axes)
            for uv in ((50.,38.),(65.,60.),(83.,38.)):
                xyz,_,_=f.first_point(f.camera(0),*uv,False)
                np.testing.assert_allclose(f.camera(0).project(xyz),uv)
                cur=a @ (xyz-np.asarray(f.camera(sign).origin))
                projected=f.K @ cur
                np.testing.assert_allclose(f.camera(sign).project(xyz),projected[:2]/projected[2])
        self.assertEqual(f.first_point(f.camera(0),59.5,44.5,False)[2],"wall")
        self.assertEqual(f.first_point(f.camera(0),59.5,44.5,True)[2],"foreground")

    def test_pose_direction_with_independent_analytical_points(self):
        rng=np.random.default_rng(960)
        xyz=rng.uniform((-1.2,-1.2,4),(1.2,1.2,10),size=(48,3))
        camera=f.camera(1)
        p=np.float32([f.camera(0).project(point) for point in xyz])
        q=np.float32([camera.project(point) for point in xyz])
        fit,n=g.pose_fit(p,q)
        self.assertGreaterEqual(n,46)
        rot,t,mask=fit
        true_r=np.asarray(camera.axes)
        true_t=-true_r @ np.asarray(camera.origin)
        np.testing.assert_allclose(rot,true_r,atol=1e-3)
        np.testing.assert_allclose(t,true_t/np.linalg.norm(true_t),atol=1e-2)
        self.assertGreater(mask.sum(),40)

    def test_saved_pairs_and_scores(self):
        folder=f.HERE
        report=s.read(folder/"results.json")
        rows=[json.loads(line) for line in (folder/"paired-results.jsonl").read_text().splitlines()]
        self.assertEqual(tuple(row["id"] for row in rows),s.ROSTER)
        for row in rows:
            self.assertEqual(tuple(row["conditions"]),s.CONDITIONS)
            self.assertEqual(np.asarray(row["forecast_burden_samples"]).shape,(3,128))
            for cond in row["conditions"].values():
                for value in cond.values():
                    self.assertEqual(value["tracked"],len(value["points0_uv"]))
                    self.assertEqual(value["tracked"],len(value["reference_endpoint_px"]))
                    self.assertLessEqual(value["consistent"],value["visible"])
                    self.assertLessEqual(value["visible"],value["tracked"])
                    if value["pose"] is not None:
                        self.assertAlmostEqual(np.linalg.norm(value["pose"]["unit_translation_10"]),1.)
        for key,value in s.summarize(rows).items():
            self.assertEqual(report[key],value)


if __name__=="__main__":
    unittest.main()
