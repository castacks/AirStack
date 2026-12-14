import unittest
import numpy as np

from analyze import REFERENCE, budget, dependence, false_failure, step_means


class AnalysisTest(unittest.TestCase):
    def test_duration_weights_and_signed_budget(self):
        t=np.linspace(.01,60,6000)
        v=np.column_stack((2+.2*t,1-.01*t,np.full_like(t,.5),np.full_like(t,.3),
                           np.full_like(t,.09),np.full_like(t,.1)))
        row=budget(t,v,40,60)
        for label,change in (("K",4),("half_variance",-.2)):
            self.assertAlmostEqual(row[label]["change"],change)
            self.assertAlmostEqual(row[label]["net"],change)
            self.assertAlmostEqual(row[label]["relative_closure"],0,places=12)
        np.testing.assert_allclose(step_means(t,np.ones_like(v),40,60),1.)

    def test_correlated_series_effective_size_and_model_sensitivity(self):
        t=np.linspace(0,60,3001)
        y=np.sin(t)+4
        v=np.column_stack((y,y,y,y,y,y))
        result=dependence(t,v,40,60,REFERENCE)["K"]
        self.assertLess(result["ess"],1000)
        self.assertEqual(false_failure(20,.1,2),false_failure(20,.1,2))
        self.assertLess(false_failure(20,.05,2)["Gaussian"]["probability"],
                        false_failure(20,.3,2)["Gaussian"]["probability"])
