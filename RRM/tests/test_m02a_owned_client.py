"""Offline process tests for the unchanged12s supervisor. No ROS/Docker/SUT."""
import base64
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time
import unittest

SUPERVISOR=Path(__file__).resolve().parents[1]/'scripts/m02a_owned_client.py'

class OwnedClientTests(unittest.TestCase):
    def setUp(self):
        # Only this test's idle Python sentinel; never select a SUT PID/group.
        self.sentinel=subprocess.Popen([sys.executable,'-B','-c','import time; time.sleep(30)'],start_new_session=True)
        self.addCleanup(self.clean_sentinel)

    def clean_sentinel(self):
        if self.sentinel.poll() is None:self.sentinel.terminate()
        self.sentinel.wait(timeout=2)

    def run_client(self,source,deadline=2,interrupt=False,inject_cleanup_failure=False):
        argv=[sys.executable,'-B',str(SUPERVISOR)]
        if inject_cleanup_failure:
            wrapper="import os,runpy,sys; orig=os.killpg; os.killpg=lambda p,s: None if s==0 else orig(p,s); runpy.run_path(sys.argv[1],run_name='__main__')"
            argv=[sys.executable,'-B','-c',wrapper,str(SUPERVISOR)]
        p=subprocess.Popen(argv,stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=subprocess.PIPE,start_new_session=True)
        self.addCleanup(lambda: self.finish_parent(p))
        p.stdin.write(json.dumps({'source':source,'deadline_s':deadline}).encode());p.stdin.close();p.stdin=None
        if interrupt:
            time.sleep(.2)
            os.kill(p.pid,signal.SIGINT)  # the newly created parent only
        stdout,stderr=p.communicate(timeout=deadline+5)
        self.assertIsNone(self.sentinel.poll())
        self.assertEqual(stderr,b'')
        report=json.loads(stdout)
        self.assertTrue(report['child_reaped'])
        self.assertTrue(report['child_proc_absent'])
        self.assertEqual(report['retry_count'],0)
        for item in report['signals_to_owned_group_only']:
            self.assertEqual(item['owned_group'],report['child_pgid'])
            self.assertNotEqual(item['owned_group'],self.sentinel.pid)
        return p.returncode,report

    @staticmethod
    def finish_parent(p):
        if p.poll() is None:
            p.terminate()
            p.wait(timeout=4)

    def test_normal_completion(self):
        code,r=self.run_client("print('normal')")
        self.assertEqual(code,0);self.assertEqual(r['child_returncode'],0)
        self.assertEqual(r['cleanup_status'],'PASS');self.assertTrue(r['owned_group_absent'])
        self.assertEqual(base64.b64decode(r['output']['stdout']['data']),b'normal\n')

    def test_child_error_does_not_become_capture_success(self):
        code,r=self.run_client('raise SystemExit(1)')
        self.assertEqual(code,0);self.assertEqual(r['cleanup_status'],'PASS')
        self.assertEqual(r['child_returncode'],1)

    def test_timeout_escalation_owned_group_only(self):
        code,r=self.run_client('import signal,time; signal.signal(signal.SIGTERM,signal.SIG_IGN); time.sleep(30)',deadline=.3)
        self.assertEqual(code,0);self.assertEqual(r['stop_reason'],'CLIENT_DEADLINE')
        self.assertEqual(r['child_returncode'],-signal.SIGKILL)
        self.assertEqual([v['signal'] for v in r['signals_to_owned_group_only']],['SIGTERM','SIGKILL'])
        self.assertTrue(r['owned_group_absent'])

    def test_interrupted_observation(self):
        code,r=self.run_client('import time; time.sleep(30)',interrupt=True)
        self.assertEqual(code,0);self.assertEqual(r['stop_reason'],'PARENT_STOP_REQUEST')
        self.assertTrue(r['owned_group_absent'])

    def test_overflow_is_failure_and_still_reaped(self):
        code,r=self.run_client("import os,time; os.write(1,b'x'*70000); time.sleep(30)")
        self.assertEqual(code,2);self.assertEqual(r['cleanup_status'],'FAIL')
        self.assertTrue(r['output_overflow']);self.assertTrue(r['owned_group_absent'])
        self.assertEqual(r['output']['stdout']['bytes'],65536)

    def test_failed_cleanup_check_is_not_success(self):
        code,r=self.run_client("print('test-double group-presence result')",inject_cleanup_failure=True)
        self.assertEqual(code,2);self.assertEqual(r['cleanup_status'],'FAIL')
        self.assertFalse(r['owned_group_absent'])
        # Only the final group-presence check is simulated; real child exited/reaped.
        with self.assertRaises(ProcessLookupError):os.killpg(r['child_pgid'],0)

    def test_invalid_deadline_never_starts_child(self):
        marker='must not execute'
        p=subprocess.run([sys.executable,'-B',str(SUPERVISOR)],
            input=json.dumps({'source':"print('"+marker+"')",'deadline_s':13}).encode(),capture_output=True,timeout=2)
        self.assertNotEqual(p.returncode,0);self.assertEqual(p.stdout,b'')
        self.assertIn(b'deadline bound',p.stderr)
        self.assertIsNone(self.sentinel.poll())

if __name__=='__main__':unittest.main()
