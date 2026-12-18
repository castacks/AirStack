import json
import unittest

import numpy as np

import feasibility as f


class FeasibilityTests(unittest.TestCase):
    def test_geometry_and_zbuffer(self):
        ray=f.rays((2,2),np.eye(3))
        np.testing.assert_equal(ray[1,1],[1,1,1])
        z=np.array([[2.,4.]])
        rays=np.array([[[0.,0.,1.],[0.,0.,1.]]])
        out=f.project_depth(z,z>0,rays,np.eye(3),np.eye(3),np.zeros(3),(2,2))
        self.assertEqual(out[0,0],2)
        self.assertTrue(np.isinf(out[1,1]))

    def test_identity_and_invalid_mask(self):
        x=np.array([.20,.90,.43])
        mask=np.array([True,True,False])
        np.testing.assert_array_equal(f.mix(x,np.ones(3),mask),x)
        np.testing.assert_allclose(f.mix(x,np.full(3,.5),mask),[.475,.825,.43])
        self.assertEqual(f.states([0.,.3,.7]),f.states([0.,.3,.7]))

    def test_frozen_receipt(self):
        r=json.loads((f.HERE/"results.json").read_text())
        self.assertEqual(r["protocol_sha256"],f.sha(f.HERE/"PROTOCOL.md"))
        self.assertEqual([int(row["stem"]) for row in r["subset"]],list(f.IDS))
        self.assertLessEqual(r["tau_upper_bound"],.30)
        self.assertTrue((np.diff(r["witness_transmission"],axis=1)<0).all())
        for row in r["subset"]:
            for m in row["modes"].values():
                self.assertLessEqual(m["supported_slant"],m["valid_axial"])
                self.assertLessEqual(m["max_spectral_tau"],r["tau_upper_bound"])
            if not row["joint_recorded_gate"]:
                self.assertEqual(row["cross_projection"]["provisional_joint_support"],0)


if __name__=="__main__":
    unittest.main()
