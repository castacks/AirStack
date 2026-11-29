"""Offline R15 pairing fixtures. Numerical bounds are synthetic only."""
import ast
import copy
import importlib.util
import json
from pathlib import Path
import unittest

ROOT = Path(__file__).resolve().parents[2]
ENG = ROOT/'RRM/engineering/F00-SIL-M02-R15'
spec = importlib.util.spec_from_file_location('pairing', ENG/'pairing_analysis.py')
pairing = importlib.util.module_from_spec(spec)
spec.loader.exec_module(pairing)


class PairingTests(unittest.TestCase):
    def setUp(self):
        self.contract = dict(common_frame='registered_world_fixture', common_clock='sim_fixture_epoch',
                             truth_source_identity='synthetic-rigid-body', max_age_s=.1,
                             max_alignment_s=.01, max_state_age_s=.1, max_gap_s=1,
                             duration_s=2, max_displacement_m=.01, max_speed_m_s=.01,
                             basis='SYNTHETIC ONLY; not approved runtime limits')
        self.evidence = dict(independent_truth=True, same_vehicle=True, frame_registered=True,
                             clock_registered=True, uncertainty_includes_registration=True,
                             contradiction=False)
        self.rows = []
        for t in (0., 1., 2.):
            common = dict(t=t, position=[0., 0., 0.], velocity=[0., 0., 0.],
                          registered_frame=self.contract['common_frame'],
                          registered_clock=self.contract['common_clock'],age_in_registered_domain_s=0.)
            truth = dict(common, source_identity='synthetic-rigid-body', kind='simulator_rigid_body',
                         position_error_m=.001, speed_error_m_s=.001)
            self.rows.append(dict(truth=truth, odometry={k:copy.deepcopy(common) for k in pairing.ODOMETRY},
                                  vehicle_state=dict(armed=False, connected=True, landed_state=1, state_t=t)))

    def result(self):
        r = pairing.analyze(self.rows, self.contract, self.evidence)
        self.assertFalse(r['runtime_release']);self.assertFalse(r['observer_policy_changed'])
        return r

    def test_stationary(self):
        self.assertEqual(self.result()['status'], 'STATIONARY_WITHIN_CONTRACT')

    def test_motion_supported(self):
        self.rows[1]['truth']['velocity'] = [.1, 0, 0]
        self.assertEqual(self.result()['status'], 'MOTION_SUPPORTED')

    def test_missing_truth(self):
        del self.rows[1]['truth']
        self.assertEqual(self.result()['status'], 'UNRESOLVED')

    def test_stale_truth(self):
        self.rows[1]['truth']['age_in_registered_domain_s'] = .2
        self.assertEqual(self.result()['reason'], 'STALE_OR_UNREGISTERED_RECORD')

    def test_inconsistent_frame(self):
        self.rows[1]['odometry'][pairing.ODOMETRY[1]]['registered_frame'] = 'map_unregistered'
        self.assertEqual(self.result()['reason'], 'INCONSISTENT_FRAME')

    def test_unregistered_clock(self):
        self.rows[1]['truth']['registered_clock'] = 'wall_epoch'
        self.assertEqual(self.result()['reason'], 'INCONSISTENT_CLOCK')

    def test_estimator_not_truth(self):
        self.rows[1]['truth']['kind'] = 'px4_estimate'
        self.assertEqual(self.result()['reason'], 'ESTIMATOR_IS_NOT_INDEPENDENT_TRUTH')

    def test_identity_and_channel_binding(self):
        self.rows[1]['truth']['source_identity'] = 'different_robot'
        self.assertEqual(self.result()['reason'], 'TRUTH_IDENTITY_MISMATCH')
        self.rows[1]['truth']['source_identity'] = 'synthetic-rigid-body'
        del self.rows[1]['odometry'][pairing.ODOMETRY[1]]
        self.assertEqual(self.result()['reason'], 'MISSING_ODOMETRY_BINDING')

    def test_corrupt_odometry_is_not_suppressed(self):
        self.rows[1]['odometry'][pairing.ODOMETRY[0]]['velocity'] = [float('nan'), 0, 0]
        self.assertEqual(self.result()['reason'], 'CORRUPT_ODOMETRY')

    def test_second_odometry_timestamp_must_be_finite(self):
        self.rows[1]['odometry'][pairing.ODOMETRY[1]]['t'] = float('nan')
        self.assertEqual(self.result()['reason'], 'INVALID_REGISTERED_TIMESTAMP')

    def test_missing_grounded_state(self):
        self.rows[1]['vehicle_state']['armed'] = None
        self.assertEqual(self.result()['status'], 'UNRESOLVED')

    def test_contradiction_and_uncertainty(self):
        self.evidence['contradiction'] = True
        self.assertEqual(self.result()['reason'], 'CONTRADICTORY_EVIDENCE')
        self.evidence['contradiction'] = False
        self.rows[1]['truth']['speed_error_m_s'] = .1
        self.assertEqual(self.result()['status'], 'UNRESOLVED')

    def test_no_default_limits(self):
        del self.contract['max_speed_m_s']
        self.assertEqual(self.result()['status'], 'UNRESOLVED')

    def test_disabled_packages_and_diagnostic_only_environment(self):
        for name in ('disabled-discovery.json', 'disabled-paired-measurement.json'):
            p = json.loads((ENG/name).read_text())
            self.assertIs(p['released'], False);self.assertIs(p['execution_authorized'], False)
        p = json.loads((ENG/'disabled-discovery.json').read_text())
        self.assertIn('ROS_DOMAIN_ID=1', p['argv']);self.assertIn('ROBOT_NAME=robot_1', p['argv'])
        self.assertEqual(p['deadline_s'], 10);self.assertEqual(p['outer_timeout_s'], 16)
        tree = ast.parse((ENG/'prepared-discovery-source.py').read_text())
        called = [n.func.attr for n in ast.walk(tree) if isinstance(n, ast.Call) and isinstance(n.func, ast.Attribute)]
        self.assertNotIn('create_subscription', called);self.assertNotIn('create_client', called)
        self.assertNotIn('create_publisher', called)
        p = json.loads((ENG/'disabled-paired-measurement.json').read_text())
        self.assertIsNone(p['truth']['topic']);self.assertIsNone(p['truth']['file_path'])
        self.assertEqual(p['duration_s'], 8);self.assertEqual(p['limit_bytes'], 4194304)


if __name__ == '__main__':
    unittest.main()
