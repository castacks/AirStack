import unittest

import numpy as np

from screen import screen


class EquilibriumScreenTest(unittest.TestCase):
    def test_stable_and_material_change(self):
        stable=np.ones((1201,2))
        self.assertEqual(screen(stable)["disposition"],"EQUIVALENT")
        drift=stable.copy()
        drift[800:1200,1]=1.5
        receipt=screen(drift)
        self.assertEqual(receipt["disposition"],"MATERIAL_DRIFT")
        self.assertTrue(receipt["widths"]["4"]["material_drift"][3])
        self.assertEqual(receipt,screen(drift))
        self.assertEqual(receipt["widths"]["4"]["valid"],2000)

    def test_incomplete_and_endpoint(self):
        self.assertEqual(screen(np.ones((1200,2)))["disposition"],"INCONCLUSIVE")
        v=np.ones((1201,2))
        v[-1]=10
        self.assertEqual(screen(v)["disposition"],"EQUIVALENT")
        v[9,0]=np.nan
        self.assertEqual(screen(v)["disposition"],"INCONCLUSIVE")

    def test_within_margin_and_uncertainty(self):
        v=np.ones((1201,2))
        v[200:400,0]=1.08
        self.assertEqual(screen(v)["disposition"],"EQUIVALENT")
        v[200:300,0]=.7
        v[300:400,0]=1.3
        self.assertEqual(screen(v)["disposition"],"INCONCLUSIVE")
