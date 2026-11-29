import unittest,copy
from pathlib import Path
from component import plan,ALLOWED
class LaunchPlanTests(unittest.TestCase):
 def snapshot(self,role='native'):return dict(role=role,argv=[ALLOWED[role],'--ros-args','-r','__ns:=/robot_1/interface'],cwd='/root/AirStack/robot/ros_ws',environment=dict(ROS_DOMAIN_ID='1',AMENT_PREFIX_PATH='/original',LD_LIBRARY_PATH='/original/lib',LD_PRELOAD='/original-observer.so',OTHER='preserve-me'))
 def test_original_argv_and_unrelated_environment_preserved(self):
  s=self.snapshot();before=copy.deepcopy(s);p=plan(s,Path('/tmp/candidate'),'run-1',123);self.assertEqual(s,before);self.assertEqual(p['argv'],s['argv']);self.assertEqual(p['environment']['OTHER'],'preserve-me')
 def test_preload_preserved_and_candidate_prepended(self):self.assertEqual(plan(self.snapshot(),Path('/tmp/candidate'),'run-1',123)['environment']['LD_PRELOAD'],'/tmp/candidate/lib/librrm_matched.so:/original-observer.so')
 def test_restore_exact_environment(self):
  s=self.snapshot();self.assertEqual(plan(s,Path('/tmp/candidate'),'run-1',123,True)['environment'],s['environment'])
 def test_server_not_redirected_to_native_plugin(self):
  p=plan(self.snapshot('server'),Path('/tmp/candidate'),'run-1',123);self.assertEqual(p['environment']['AMENT_PREFIX_PATH'],'/original')
 def test_output_is_bound_run_role(self):self.assertEqual(plan(self.snapshot(),Path('/tmp/candidate'),'run-1',123)['environment']['RRM_MATCHED_FILE'],'/root/AirStack/robot/ros_ws/.rrm-diagnostics/run-1/native.bin')
 def test_wrong_role_binary_rejected(self):
  s=self.snapshot();s['argv'][0]='/bin/sh'
  with self.assertRaises(AssertionError):plan(s,Path('/tmp/candidate'),'run-1',123)
 def test_foreign_domain_rejected(self):
  s=self.snapshot();s['environment']['ROS_DOMAIN_ID']='197'
  with self.assertRaises(AssertionError):plan(s,Path('/tmp/candidate'),'run-1',123)
 def test_instrumented_baseline_not_silently_reused(self):
  s=self.snapshot();s['environment']['RRM_MATCHED_READBACK']='1'
  with self.assertRaises(AssertionError):plan(s,Path('/tmp/candidate'),'run-1',123)
 def test_path_traversal_rejected(self):
  with self.assertRaises(AssertionError):plan(self.snapshot(),Path('/tmp/candidate'),'../run',123)
if __name__=='__main__':unittest.main(verbosity=2)
