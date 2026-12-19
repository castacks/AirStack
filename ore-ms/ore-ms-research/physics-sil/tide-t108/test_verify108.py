"""Verification of capped action bounds and immutable evidence."""
import unittest

from verify108 import ACTIONS, HERE, envelope, margin, read, sha, stride_decision


class DecisionTests(unittest.TestCase):
    def setUp(self):
        self.frozen = read(HERE.parent/"tide-t107/results.json")
        self.support = {int(k):v for k,v in self.frozen["support"].items()} | {0:0.}

    def test_global_progress_and_terminal_labels(self):
        result = envelope(self.support)
        self.assertEqual(result["incorrect_capped_progress_corners"],0)
        self.assertEqual(result["corner_states"],15360)
        self.assertEqual(result["symbolic_pair_checks"],69120)
        self.assertEqual(result["selected_labels_at_corners"]["2"],[2,3])
        self.assertEqual(result["selected_labels_at_corners"]["4"],[3])
        self.assertAlmostEqual(result["minimum_margin_3_vs_slower_by_remaining_group"]["4"]["2"],
                               .07611650485436888)

    def test_best_case_tie_is_outside_box(self):
        c,w,v = margin(3,2,4,2,True,self.support)
        q = -(c+v)/w
        self.assertGreater(q,1.)
        self.assertAlmostEqual(c+w*q+v,0.)
        self.assertAlmostEqual((c+w)/-v,1.6343042071197407)

    def test_quality_can_change_terminal_label_without_changing_destination(self):
        low,_ = stride_decision(118,3,ACTIONS,self.support,(0.,0.,0.),True)
        high,_ = stride_decision(118,3,ACTIONS,self.support,(0.,1.,1.),True)
        self.assertNotEqual(low,high)
        self.assertEqual(min(120,118+low),min(120,118+high))

    def test_frozen_report_pin(self):
        manifest = read(HERE.parent/"tide-t107/evidence.json")
        self.assertEqual(sha(HERE.parent/"tide-t107/results.json"),manifest["results_sha256"])
        self.assertEqual(self.frozen["effects"]["N2"]["ci"],[0.,0.])


if __name__=="__main__":
    unittest.main()
