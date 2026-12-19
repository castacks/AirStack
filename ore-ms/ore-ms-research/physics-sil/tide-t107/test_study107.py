"""Route, clock, policy and evaluation boundary checks."""
from unittest import TestCase
from unittest.mock import Mock, patch

import numpy as np

import study107 as study


class NavigationTests(TestCase):
    def test_hold_consumes_tick_and_cannot_create_a_factor(self):
        mission = study.Mission("N3",np.eye(3))
        mission.estimator.step = Mock()
        support = {1:1.,2:.9,3:.8}
        mission.acquire(0,object(),.2)
        mission.estimator.rows.append({"pose":np.eye(4).tolist()})
        with patch.object(study,"stride_decision",return_value=(0,{})):
            self.assertEqual(mission.decide(0,[1,2,3],support,[1.,1.,1.]),0)
            self.assertEqual(mission.decide(1,[1,2,3],support,[1.,1.,1.]),0)
        self.assertEqual(mission.route,0)
        self.assertEqual(mission.estimator.step.call_count,1)
        self.assertNotIn(0,study.choices([1,2,3],mission.consecutive,mission.holds))
        self.assertNotIn(0,study.choices([1,2,3],0,12))
        self.assertEqual([d["tick"] for d in mission.decisions],[0,1])

    def test_n0_stride_and_route_cap(self):
        mission = study.Mission("N0",np.eye(3))
        mission.estimator.rows.append({"pose":np.eye(4).tolist()})
        mission.route = 119
        self.assertEqual(mission.decide(20,[1,2,3],{},[]),2)
        self.assertEqual(mission.route,120)

    def test_adaptive_utility_balances_support_and_progress(self):
        # Same available actions can favor support or progress with different expected quality.
        support = {1:1.,2:.5,3:.4}
        a,_ = study.stride_decision(10,2,[1,2,3],support,[1.,1.,1.],True)
        b,_ = study.stride_decision(10,2,[1,2,3],support,[.1,.1,.1],True)
        self.assertEqual((a,b),(1,3))

    def test_exact_spatial_scoring_preserves_missing_checkpoints(self):
        m = study.Mission("N2",np.eye(3))
        m.arrivals = [{"route":i} for i in (0,3,6)]
        m.estimator.rows = [{"pose":x} for x in (np.eye(4).tolist(),None,np.eye(4).tolist())]
        truth = np.tile(np.eye(4),(121,1,1))
        r = study.spatial(m,truth,[0,3,6,12])
        self.assertEqual(r["indices"],[0,6])
        self.assertEqual(r["relative_spans"],[[0,6,0.]])
        self.assertEqual(r["rmse_m"],0.)

    def test_same_route_at_different_tick_is_different_acquisition(self):
        a,b = (study.Mission(x,np.eye(3)) for x in ("N2","N3"))
        a.arrivals = [{"tick":0,"route":0},{"tick":1,"route":3}]
        b.arrivals = [{"tick":0,"route":0},{"tick":2,"route":3}]
        self.assertTrue(study.compare_actions(a,b,[1.]*7)["different_acquisition_schedule"])
