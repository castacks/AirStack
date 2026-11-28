"""Deterministic synthetic measurement tests, never SIL episode evidence."""
import importlib.util
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

TOOL = Path(__file__).resolve().parents[1]/'scripts/f00_aut17_metrics.py'
spec = importlib.util.spec_from_file_location('f00_aut17_metrics', TOOL)
module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)


def fixture():
    identity = {'clock_id': 'registered-sim', 'epoch_id': 'synthetic-1', 'frame_id': 'map'}
    return {'schema': 'f00-aut17-normalized/v1', 'run_id': 'SYNTHETIC', **identity,
            'provenance_note': 'Authored test data; not flight evidence.', 'ground_z_m': 10,
            'windows_s': dict(command=0, liftoff=1, hover_start=15, hover_end=16, end=20),
            'samples': [dict(t_s=t, x_m=x, y_m=0, z_m=z+10, tilt_deg=15,
                             body_yaw_rate_rad_s=-1, **identity)
                        for t, x, z in [(0, 0, 0), (1, 0, 0), (15, .5, 5.3), (16, .5, 4.7), (20, 0, 0)]],
            'takeoff_result': {'t_s': 15, 'success': True},
            'terminal_state': {'t_s': 20, 'armed': False, 'landed_state': 1}}


class MetricsTests(unittest.TestCase):
    def test_exact_limits_and_nonzero_ground(self):
        r = module.assess(fixture())
        self.assertEqual(len(r['criteria']), 6)
        self.assertTrue(all(x['status'] == 'WITHIN_SAMPLED_LIMITS' for x in r['criteria'].values()))
        self.assertEqual(r['system_acceptance'], 'NOT_ESTABLISHED')
        self.assertFalse(r['runtime_executed'])

    def test_observed_limit_breaches(self):
        for field, value, label in [('z_m', 15.31, 'AUT17-K2'), ('x_m', .501, 'AUT17-K3'),
                                    ('tilt_deg', 15.01, 'AUT17-K4'), ('body_yaw_rate_rad_s', -1.01, 'AUT17-K4')]:
            with self.subTest(field=field):
                d = fixture(); d['samples'][2][field] = value
                self.assertEqual(module.assess(d)['criteria'][label]['status'], 'EXCEEDS_LIMIT')

    def test_hover_undershoot(self):
        d=fixture(); d['samples'][3]['z_m']=14.69
        self.assertEqual(module.assess(d)['criteria']['AUT17-K2']['status'], 'EXCEEDS_LIMIT')

    def test_missing_results_not_success(self):
        d=fixture(); del d['terminal_state']; del d['takeoff_result']
        r=module.assess(d)['criteria']
        self.assertEqual(r['AUT17-K1']['status'], 'INCOMPLETE')
        self.assertEqual(r['AUT17-K6']['status'], 'INCOMPLETE')

    def test_action_failure_and_armed_terminal(self):
        d=fixture(); d['takeoff_result']['success']=False; d['terminal_state']['armed']=True
        r=module.assess(d)['criteria']
        self.assertEqual(r['AUT17-K1']['status'], 'EXCEEDS_LIMIT')
        self.assertEqual(r['AUT17-K6']['status'], 'EXCEEDS_LIMIT')

    def test_no_crossing_is_incomplete(self):
        d=fixture()
        for row in d['samples']: row['z_m']=10
        self.assertEqual(module.assess(d)['criteria']['AUT17-K5']['status'], 'INCOMPLETE')

    def test_late_observation_does_not_prove_late_crossing(self):
        d=fixture(); d['samples'][2]['z_m']=14
        self.assertEqual(module.assess(d)['criteria']['AUT17-K5']['status'], 'INCOMPLETE')

    def test_missing_liftoff_not_extrapolated(self):
        d=fixture(); del d['samples'][1]
        self.assertEqual(module.assess(d)['criteria']['AUT17-K3']['status'], 'INCOMPLETE')

    def test_nonfinite_boolean_and_reset_rejected(self):
        for value in [float('nan'), float('inf'), True]:
            with self.subTest(value=value):
                d=fixture(); d['samples'][0]['z_m']=value
                with self.assertRaises(ValueError): module.assess(d)
        d=fixture(); d['samples'][2]['t_s']=1
        with self.assertRaises(ValueError): module.assess(d)

    def test_mixed_identity_rejected(self):
        for key in ['clock_id', 'epoch_id', 'frame_id']:
            d=fixture(); d['samples'][2][key]='other'
            with self.assertRaises(ValueError): module.assess(d)

    def test_invalid_or_missing_metadata(self):
        for key in ['clock_id', 'epoch_id', 'frame_id', 'provenance_note']:
            d=fixture(); d[key]=''
            with self.assertRaises(ValueError): module.assess(d)
        d=fixture(); d['windows_s']['hover_end']=20
        with self.assertRaises(ValueError): module.assess(d)

    def test_terminal_types_and_time(self):
        for key,value in [('armed',0),('landed_state',True),('landed_state',8),('t_s',19)]:
            d=fixture(); d['terminal_state'][key]=value
            with self.assertRaises(ValueError): module.assess(d)

    def test_unknown_ground_state_is_incomplete(self):
        d=fixture(); d['terminal_state']['landed_state']=0
        self.assertEqual(module.assess(d)['criteria']['AUT17-K6']['status'], 'INCOMPLETE')

    def test_empty_hover_window_is_incomplete(self):
        d=fixture(); d['windows_s']['hover_start']=17; d['windows_s']['hover_end']=18
        self.assertEqual(module.assess(d)['criteria']['AUT17-K2']['status'], 'INCOMPLETE')

    def test_sparse_samples_never_establish_system_acceptance(self):
        r=module.assess(fixture())
        self.assertEqual(r['maximum_observed_gap_s'],14)
        self.assertTrue(r['coverage'].startswith('UNVERIFIED'))
        self.assertEqual(r['system_acceptance'],'NOT_ESTABLISHED')

    def test_cli_hashes_and_exclusive_output(self):
        with tempfile.TemporaryDirectory() as tmp:
            inp=Path(tmp)/'input.json'; out=Path(tmp)/'result.json'
            inp.write_text(json.dumps(fixture()))
            args=[sys.executable,'-B',str(TOOL),'--input',str(inp),'--output',str(out)]
            r=subprocess.run(args,capture_output=True,text=True)
            self.assertEqual(r.returncode,0,r.stderr)
            before=out.read_bytes(); self.assertEqual(len(json.loads(before)['input_sha256']),64)
            self.assertNotEqual(subprocess.run(args,capture_output=True).returncode,0)
            self.assertEqual(out.read_bytes(),before)


if __name__ == '__main__':
    unittest.main()
