import copy,importlib.util,json,unittest
from pathlib import Path
spec=importlib.util.spec_from_file_location('collector',Path(__file__).with_name('collect_trace.py'));c=importlib.util.module_from_spec(spec);spec.loader.exec_module(c)
ROOT=Path(__file__).resolve().parents[4]
raw=ROOT/'RRM/evidence/F00-SIL-M02-R33/native-wire-fixtures.stdout.txt'
fixtures={}
for line in raw.read_text().splitlines():
 if line.startswith('{'):
  x=json.loads(line);assert x['offline_fixture'];fixtures.setdefault(x['case'],[]).append(x['event'])
class Collector(unittest.TestCase):
 def test_actual_cpp_serialization(self):
  for name,events in fixtures.items():
   with self.subTest(case=name):self.assertEqual(c.validate_trace(events)['trace_completeness'],'PASS')
 def test_open_boundary_attempt_not_reported_complete(self):
  x=copy.deepcopy(fixtures['valid'][:3]);summary=copy.deepcopy(fixtures['valid'][-1]);summary.update(captured=3,sent=3,last_completed=0);x.append(summary)
  result=c.validate_trace(x);self.assertEqual(result['attempt_coverage'],'PARTIAL_WINDOW');self.assertEqual(result['unresolved_requests'],[1])
 def test_missing_summary(self):
  with self.assertRaises(ValueError):c.validate_trace(fixtures['valid'][:-1])
 def test_missing_event(self):
  with self.assertRaises(ValueError):c.validate_trace(fixtures['valid'][1:])
 def test_logging_failure(self):
  x=copy.deepcopy(fixtures['valid']);x[-1]['publish_failed']=1
  with self.assertRaises(ValueError):c.validate_trace(x)
 def test_sequence_corruption(self):
  x=copy.deepcopy(fixtures['valid']);x[1]['seq']=99
  with self.assertRaises(ValueError):c.validate_trace(x)
 def test_wrong_freshness_deadline(self):
  x=copy.deepcopy(fixtures['valid']);x[-2]['freshness_deadline_ns']=1
  with self.assertRaises(ValueError):c.validate_trace(x)
 def test_nonfinite_or_unknown_event(self):
  for key,value in [('double_value',float('nan')),('code',99)]:
   x=copy.deepcopy(fixtures['valid']);x[0][key]=value
   with self.assertRaises(ValueError):c.validate_trace(x)
if __name__=='__main__':unittest.main(verbosity=2)
