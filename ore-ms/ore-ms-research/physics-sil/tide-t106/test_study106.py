"""Verify marginalization, gauge handling, and descriptor eviction."""
import unittest

import cv2
import numpy as np
from numpy.testing import assert_allclose

from graph import Graph, matrix, rigid_inverse, schur
from study106 import Estimator, extract


class MarginalizationTests(unittest.TestCase):
    def test_full_and_reduced_nonzero_gradient(self):
        rng = np.random.default_rng(106)
        j = rng.normal(size=(24,12))
        h = j.T @ j
        g = j.T @ rng.normal(size=len(j))
        removed = np.arange(6)
        reduced, gradient = schur(h,g,removed)
        solution = np.linalg.solve(h,-g)[6:]
        assert_allclose(np.linalg.solve(reduced,-gradient),solution,atol=1e-14)
        for v in (solution,np.ones(6),np.zeros(6)):
            u = np.linalg.solve(h[:6,:6],-g[:6]-h[:6,6:]@v)
            full = np.r_[u,v]
            delta = full@h@full/2+g@full-(v@reduced@v/2+gradient@v)
            self.assertAlmostEqual(delta,-g[:6]@np.linalg.solve(h[:6,:6],g[:6])/2)

    def test_rank_deficiency_and_inconsistent_gradient(self):
        h = np.array([[2.,0.,1.],[0.,0.,0.],[1.,0.,3.]])
        reduced,gradient = schur(h,np.array([.4,0.,.5]),np.array([0,1]))
        assert_allclose(reduced,[[2.5]])
        assert_allclose(gradient,[.3])
        with self.assertRaises(ValueError):
            schur(h,np.array([.4,1.,.5]),np.array([0,1]))

    def test_anchor_eviction_retains_information_and_consumes_edges(self):
        graph = Graph()
        graph.poses = {0:np.zeros(6),1:np.array([.3,.1,0,0,.01,0]),
                       2:np.array([.7,.2,.05,.01,.03,0])}
        graph.edges = [(i,j,rigid_inverse(matrix(graph.poses[j])) @ matrix(graph.poses[i]))
                       for i,j in ((0,1),(0,2),(1,2))]
        _,h,g = graph.normal(graph.edges)
        record = graph.evict(0)
        self.assertEqual(record["consumed_factors"],2)
        self.assertEqual(len(graph.edges),1)
        _,h2,g2 = graph.normal(graph.edges)
        assert_allclose(h2,h,atol=1e-11)
        assert_allclose(g2,g,atol=1e-12)
        saved = graph.poses[2].copy()
        graph.evict(1)
        graph.optimize()
        assert_allclose(graph.poses[2],saved,atol=1e-10)
        self.assertEqual(len(graph.edges),0)

    def test_current_feature_budget(self):
        cv2.setNumThreads(1)
        image = np.random.default_rng(1).integers(0,256,(200,200,3),dtype=np.uint8)
        depth = np.full((200,200),5.)
        depth[:,:100] = 7.
        k = np.array([[100.,0,100.],[0,100.,100.],[0,0,1.]])
        obs = extract(image,depth,k)
        self.assertLessEqual(len(obs.descriptors),400)
        app = Estimator("P0",k,None)
        # Identical images provide a zero-motion but well-constrained metric fixture.
        for i in range(6):
            app.step(i,.1*i,obs,None)
        self.assertEqual(len(app.active),4)
        self.assertEqual(app.rows[-1]["processing_keyframes"],5)
        self.assertTrue(all(r["pose"] is not None for r in app.rows))
        first_removed = app.rows[4]["eviction"]
        self.assertNotIn(first_removed,app.active)
        self.assertNotIn(first_removed,[x["source"] for x in app.rows[5]["attempts"]])


if __name__ == "__main__":
    unittest.main()
