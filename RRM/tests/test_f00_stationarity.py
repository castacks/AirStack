"""R14 offline synthetic criterion and unchanged R13 observer-stop regression."""
import copy
import importlib.util
import json
from pathlib import Path
import sys
import unittest

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT/'RRM/scripts'))
import f00_sil_observer as observer
spec = importlib.util.spec_from_file_location('stationarity_reference', ROOT/'RRM/engineering/F00-SIL-M02-R14/stationarity_reference.py')
reference = importlib.util.module_from_spec(spec)
spec.loader.exec_module(reference)


class StationarityTests(unittest.TestCase):
    def setUp(self):
        # All numerical limits below are synthetic, never operational proposals.
        self.contract = dict(duration_s=2, max_gap_s=1, max_alignment_s=.02,
                             max_state_age_s=.1, max_displacement_m=.01,
                             max_speed_m_s=.01, basis='SYNTHETIC fixture only')
        self.evidence = dict(independent_truth=True, same_vehicle=True,
                             frame_registered=True, clock_registered=True,
                             uncertainty_includes_registration=True, contradiction=False)
        self.samples = [dict(t=t, odom_t=t, state_t=t, position=[0, 0, 0],
                             velocity=[0, 0, 0], position_error_m=.001,
                             speed_error_m_s=.001, armed=False,
                             connected=True, landed_state=1) for t in (0, 1, 2)]

    def assess(self):
        r = reference.assess(self.samples, self.contract, self.evidence)
        self.assertFalse(r['runtime_release'])
        self.assertFalse(r['observer_policy_changed'])
        return r['status']

    def test_stationary_truth(self):
        self.assertEqual(self.assess(), 'STATIONARY_WITHIN_CONTRACT')

    def test_moving_truth_velocity(self):
        self.samples[1]['velocity'][0] = .02
        self.assertEqual(self.assess(), 'MOTION_SUPPORTED')

    def test_displacement_without_velocity(self):
        self.samples[-1]['position'][0] = .1
        self.assertEqual(self.assess(), 'MOTION_SUPPORTED')

    def test_missing_or_single_truth(self):
        for s in ([], self.samples[:1]):
            self.assertEqual(reference.assess(s, self.contract, self.evidence)['status'], 'UNRESOLVED')

    def test_stale_and_reversed_truth(self):
        for t in (3, 0, -1):
            self.samples[1]['t'] = t
            self.assertEqual(self.assess(), 'UNRESOLVED')

    def test_stale_state_or_misaligned_odometry(self):
        for key in ('state_t', 'odom_t'):
            saved = copy.deepcopy(self.samples)
            self.samples[1][key] = -5
            self.assertEqual(self.assess(), 'UNRESOLVED')
            self.samples = saved

    def test_unknown_provenance_or_contradiction(self):
        for key in self.evidence:
            saved = self.evidence[key]
            self.evidence[key] = key == 'contradiction'
            self.assertEqual(self.assess(), 'UNRESOLVED')
            self.evidence[key] = saved

    def test_unsafe_unknown_vehicle(self):
        for key, value in (('armed', True), ('armed', None), ('connected', False), ('landed_state', 2)):
            saved = copy.deepcopy(self.samples)
            self.samples[1][key] = value
            self.assertEqual(self.assess(), 'UNRESOLVED')
            self.samples = saved

    def test_uncertainty_overlap(self):
        self.samples[1]['speed_error_m_s'] = .02
        self.assertEqual(self.assess(), 'UNRESOLVED')

    def test_invalid_uncertainty_nonfinite_and_missing(self):
        for value in (-1, float('nan'), None):
            self.samples[1]['speed_error_m_s'] = value
            self.assertEqual(self.assess(), 'UNRESOLVED')
        del self.samples[1]['speed_error_m_s']
        self.assertEqual(self.assess(), 'UNRESOLVED')

    def test_no_default_or_unjustified_budget(self):
        for key in tuple(self.contract):
            saved = self.contract.pop(key)
            self.assertEqual(self.assess(), 'UNRESOLVED')
            self.contract[key] = saved
        self.contract['basis'] = ''
        self.assertEqual(self.assess(), 'UNRESOLVED')

    def test_short_duration(self):
        self.contract['duration_s'] = 8
        self.assertEqual(self.assess(), 'UNRESOLVED')

    def test_r13_exact_stop_and_covariance(self):
        rows = [json.loads(line) for line in (ROOT/'RRM/evidence/F00-SIL-M02-R13/telemetry.jsonl').read_text().splitlines()]
        record = next(r['data'] for r in rows if r['kind'] == 'message')
        self.assertEqual(observer.unsafe(record['topic'], record['message'], {}), 'MOTION_UNRESOLVED')
        for key in ('pose', 'twist'):
            self.assertEqual(record['message'][key]['covariance'], [0.0]*36)
        self.assertEqual(rows[-1]['data']['stop_reasons'], ['MOTION_UNRESOLVED'])
        # Even synthetic stationary independent truth cannot relax runtime policy.
        self.assertEqual(self.assess(), 'STATIONARY_WITHIN_CONTRACT')
        self.assertEqual(observer.unsafe(record['topic'], record['message'], {}), 'MOTION_UNRESOLVED')

    def test_existing_motion_policy_position_and_nonfinite(self):
        d = dict(pose={'pose': {'position': dict(x=0., y=0., z=0.)}},
                 twist={'twist': {'linear': dict(x=0., y=0., z=0.)}})
        initial = {}
        self.assertIsNone(observer.unsafe('/test/odometry', d, initial))
        changed = copy.deepcopy(d)
        changed['pose']['pose']['position']['x'] = .000001
        self.assertEqual(observer.unsafe('/test/odometry', changed, initial), 'MOTION_UNRESOLVED')
        d['twist']['twist']['linear']['x'] = float('nan')
        self.assertEqual(observer.unsafe('/test/odometry', d, {}), 'NONFINITE_ODOMETRY')


if __name__ == '__main__':
    unittest.main()
