import copy
import hashlib
import importlib.util
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import patch

HERE=Path(__file__).resolve().parent
sys.path.insert(0,str(HERE))
import truth_recorder as m


def contract():
    b=dict(run_id='r29fixture',capture_id='r29fixture',epoch='epoch',body_path='/World/base_link/body',
        position_frame='stage_declared',orientation_frame='body_to_stage_declared',
        linear_velocity_frame='world_declared',angular_velocity_frame='RAW_UNREGISTERED',
        units=dict(position='m',linear_velocity='m/s',angular_velocity='rad/s',time='s',quaternion='xyzw'),
        source_kind='physx_dynamic_control',source_sha256=hashlib.sha256((HERE/'truth_recorder.py').read_bytes()).hexdigest(),
        configuration_sha256='b'*64,max_gap_s=.5,max_age_s=.1,max_records=128,max_bytes=3*1024*1024,max_duration_s=8,sample_period_s=.1)
    return dict(base=b,timing=dict(clock_id=m.clock_id(),startup_s=.5,progress_s=.5,
           acquisition_s=.05,serialization_s=.02,write_s=.05,total_s=.15,decision='FIXTURE_ONLY'))


def body():return dict(position=[1.,2.,3.],quaternion=[0.,0.,0.,1.],linear_velocity=[0.,0.,0.],angular_velocity=[0.,0.,0.])


class FakeClock:
    def __init__(self):self.t=100.
    def __call__(self):return self.t
    def advance(self,delta):self.t+=delta


class Qualification(unittest.TestCase):
    def setUp(self):
        self.tmp=tempfile.TemporaryDirectory();self.addCleanup(self.tmp.cleanup);self.d=Path(self.tmp.name)
        self.c=contract();self.clock=FakeClock();self.open_recorders=[];self.addCleanup(self.cleanup_recorders)
    def cleanup_recorders(self):
        for r in self.open_recorders:
            if not r.closed:r.fail('TEST_CLEANUP')
    def recorder(self,getter=None):
        r=m.TimedRecorder(self.d,self.c,monotonic=self.clock,wall=lambda:1000+self.clock(),getter=getter or (lambda *args:body()));self.open_recorders.append(r);return r
    def sample(self,r,sim=1.):r.acquire(sim,{'/World/base_link':object()})
    def healthy(self):
        w=m.Watchdog(self.c,self.clock());r=self.recorder()
        for i in range(32):
            self.clock.t=100+i*.25;self.sample(r,1+i*.25)
            w.inspect(m.bounded_json(self.d/'progress.json'),self.clock())
        self.clock.t=107.9;r.close()
        status=m.bounded_json(self.d/'progress.json')
        receipt=m.attest(self.d,self.c,w,status,self.clock())
        return r,receipt
    def test_healthy_acquisition_commit_and_aggregate(self):
        r,a=self.healthy();v=m.verify(r.path,self.c,a)
        self.assertEqual(v['samples'],32);self.assertEqual(v['integrity'],'PASS')
        self.assertIn('unverified',v['freshness'])
        raw=r.path.read_text();self.assertNotIn('sim_now_s',raw)
    def test_delayed_getter_no_false_healthy(self):
        def getter(*args):self.clock.advance(.2);return body()
        r=self.recorder(getter)
        with self.assertRaisesRegex(ValueError,'ACQUISITION_LIMIT'):self.sample(r)
        self.assertTrue(r.failed)
        with self.assertRaises(ValueError):m.verify_journal(r.path,self.c)
    def test_delayed_write(self):
        r=self.recorder()
        def fsync(fd):self.clock.advance(.2)
        with patch.object(m.os,'fsync',side_effect=fsync):
            with self.assertRaisesRegex(ValueError,'WRITE_LIMIT'):self.sample(r)
        with self.assertRaises(ValueError):m.verify_journal(r.path,self.c)
    def test_delayed_serialization(self):
        r=self.recorder();original=m.encode
        def enc(x):self.clock.advance(.03);return original(x)
        with patch.object(m,'encode',side_effect=enc):
            with self.assertRaisesRegex(ValueError,'SERIALIZATION_LIMIT'):self.sample(r)
    def test_total_latency_including_receipt(self):
        r=self.recorder();r.c['timing']['total_s']=.06
        def fsync(fd):self.clock.advance(.04)
        with patch.object(m.os,'fsync',side_effect=fsync):
            with self.assertRaisesRegex(ValueError,'TOTAL_COMMIT_LIMIT'):self.sample(r)
    def test_no_first_sample_external(self):
        w=m.Watchdog(self.c,100)
        with self.assertRaisesRegex(ValueError,'NO_FIRST_SAMPLE'):w.inspect(None,100.51)
        with self.assertRaises(ValueError):w.inspect(None,100.52)
    def test_no_first_sample_producer(self):
        r=self.recorder();self.clock.t=100.51
        with self.assertRaisesRegex(ValueError,'NO_FIRST_SAMPLE'):self.sample(r)
    def test_external_getter_stall(self):
        r=self.recorder();r.status['attempt_started']=100;r._status('acquiring')
        w=m.Watchdog(self.c,100)
        with self.assertRaisesRegex(ValueError,'STALLED_ACQUIRING'):w.inspect(m.bounded_json(self.d/'progress.json'),100.06)
    def test_external_write_stall(self):
        r=self.recorder();r._status('writing');w=m.Watchdog(self.c,100)
        with self.assertRaisesRegex(ValueError,'STALLED_WRITING'):w.inspect(m.bounded_json(self.d/'progress.json'),100.06)
    def test_post_sample_stall_external_and_local(self):
        r=self.recorder();self.sample(r);w=m.Watchdog(self.c,100)
        with self.assertRaisesRegex(ValueError,'PRODUCER_STALL'):w.inspect(m.bounded_json(self.d/'progress.json'),100.51)
        self.clock.t=100.51
        with self.assertRaisesRegex(ValueError,'PRODUCER_STALL'):self.sample(r,1.51)
    def test_duplicate_regression_sim(self):
        for sim in (1.,.9):
            with self.subTest(sim=sim),tempfile.TemporaryDirectory() as t:
                self.d=Path(t);r=self.recorder();self.sample(r);self.clock.t=100.25
                with self.assertRaisesRegex(ValueError,'SIM_DUPLICATE'):self.sample(r,sim)
                self.clock.t=100
    def test_monotonic_regression(self):
        r=self.recorder();self.clock.t=99
        with self.assertRaisesRegex(ValueError,'MONOTONIC_REGRESSION'):self.sample(r)
    def test_observer_stall_rejects_later_fresh_progress(self):
        r=self.recorder();self.sample(r);w=m.Watchdog(self.c,100)
        s=m.bounded_json(self.d/'progress.json');w.inspect(s,100)
        s.update(last_commit=101.,stage_started=101.,committed=2)
        with self.assertRaisesRegex(ValueError,'WATCHDOG_SAMPLING_GAP'):w.inspect(s,101.)
    def test_late_first_commit_not_hidden_by_later_progress(self):
        r=self.recorder();self.sample(r);s=m.bounded_json(self.d/'progress.json')
        s.update(first_commit=100.6,last_commit=100.6,stage_started=100.6)
        with self.assertRaisesRegex(ValueError,'NO_FIRST_SAMPLE'):m.Watchdog(self.c,100).inspect(s,100.6)
    def test_clock_domain_mismatch(self):
        r=self.recorder();status=m.bounded_json(self.d/'progress.json');status['clock_id']='different_boot'
        with self.assertRaisesRegex(ValueError,'CLOCK_DOMAIN'):m.Watchdog(self.c,100).inspect(status,100)
    def test_sim_clock_different_scale_no_cross_subtraction(self):
        r=self.recorder();self.sample(r,100000.);self.clock.t=100.25;self.sample(r,100000.1)
        self.assertEqual(r.count,2)
    def test_early_or_aborted_shutdown(self):
        r=self.recorder();self.sample(r)
        with self.assertRaisesRegex(ValueError,'INCOMPLETE_DURATION'):r.close()
    def test_abort_latches_no_restart(self):
        r=self.recorder();m.atomic_json(self.d/'abort.json',{'reason':'test'})
        with self.assertRaisesRegex(ValueError,'WATCHDOG_ABORT'):self.sample(r)
        with self.assertRaisesRegex(ValueError,'CLOSED'):self.sample(r)
    def test_missing_attestation_never_fresh(self):
        r,a=self.healthy()
        with self.assertRaisesRegex(ValueError,'WATCHDOG_ATTESTATION'):m.verify(r.path,self.c,{})
        self.assertEqual(m.verify_journal(r.path,self.c)['freshness'],'NOT_ATTESTED_WITHOUT_INDEPENDENT_WATCHDOG')
    def test_corruption_and_missing_commit(self):
        r,a=self.healthy();raw=r.path.read_bytes()
        r.path.write_bytes(raw[:-5])
        with self.assertRaises(ValueError):m.verify(r.path,self.c,a)
    def test_invalid_timing_and_missing_production_limits(self):
        c=contract();c['timing']['acquisition_s']=None
        with self.assertRaises(ValueError):m.contract_check(c)
        c=contract();c['timing']['startup_s']=.6
        with self.assertRaises(ValueError):m.contract_check(c)
        t=dict(acquisition_start=1.,acquisition_end=.9,serialization_start=1.,serialization_end=1.,write_start=1.,write_end=1.,clock_id=self.c['timing']['clock_id'])
        with self.assertRaisesRegex(ValueError,'MONOTONIC_ORDER'):m.timing_check(t,self.c)
    def test_getter_failure_attempt_retained(self):
        def bad(*args):raise ValueError('missing_handle')
        r=self.recorder(bad)
        with self.assertRaises(ValueError):self.sample(r)
        status=m.bounded_json(self.d/'progress.json');self.assertTrue(status['failed']);self.assertEqual(status['attempt'],1);self.assertIn('missing_handle',status['reason'])
    def test_external_observer_latches_real_blocked_producer(self):
        for stage in ('acquisition','commit'):
            with self.subTest(stage=stage),tempfile.TemporaryDirectory() as tmp:
                d=Path(tmp);c=contract()
                code="""import sys,json,time
sys.path.insert(0,sys.argv[1]);import truth_recorder as m
c=json.loads(sys.argv[3])
while not (m.Path(sys.argv[2])/'watchdog-armed.json').exists():time.sleep(.001)
r=m.TimedRecorder(sys.argv[2],c)
def getter(*args):
 time.sleep(5)
 return dict(position=[0.,0.,0.],quaternion=[0.,0.,0.,1.],linear_velocity=[0.,0.,0.],angular_velocity=[0.,0.,0.])
r.getter=getter
if sys.argv[4]=='commit':
 r.getter=lambda *args:dict(position=[0.,0.,0.],quaternion=[0.,0.,0.,1.],linear_velocity=[0.,0.,0.],angular_velocity=[0.,0.,0.])
 m.os.fsync=lambda fd:time.sleep(5)
r.acquire(1.,{'/World/base_link':object()})
"""
                started=m.time.monotonic()
                child=subprocess.Popen([sys.executable,'-B','-c',code,str(HERE),tmp,json.dumps(c),stage],stdout=subprocess.PIPE,stderr=subprocess.PIPE,start_new_session=True)
                try:
                    # observe starts before producer status; it survives a blocked producer.
                    with self.assertRaises(ValueError):m.observe(d,c)
                    result=m.bounded_json(d/'watchdog-result.json');self.assertEqual(result['verdict'],'FAIL');self.assertEqual(result['reason'],'STALLED_ACQUIRING' if stage=='acquisition' else 'STALLED_WRITING');self.assertTrue((d/'abort.json').exists())
                    with self.assertRaises(ValueError):m.verify_journal(d/'r29fixture.jsonl',c)
                    print(json.dumps(dict(fixture='real_blocked_'+stage,verdict=result,elapsed=m.time.monotonic()-started)))
                finally:
                    if child.poll() is None:child.terminate()
                    child.communicate(timeout=2)
    def test_observer_enable_disable_on_failure(self):
        with self.assertRaisesRegex(ValueError,'NO_FIRST_SAMPLE'):m.observe(self.d,self.c,enable_once=True)
        self.assertFalse(m.bounded_json(self.d/'capture.json')['enabled'])
        self.assertTrue((self.d/'abort.json').exists())
    def test_real_healthy_producer_and_independent_observer(self):
        c=contract();c['timing'].update(acquisition_s=.2,serialization_s=.2,write_s=.2,total_s=.4)
        code="""import sys,json,time
sys.path.insert(0,sys.argv[1]);import truth_recorder as m
c=json.loads(sys.argv[3]);d=m.Path(sys.argv[2])
while not (d/'capture.json').exists():time.sleep(.001)
r=m.TimedRecorder(d,c,getter=lambda *args:dict(position=[0.,0.,0.],quaternion=[0.,0.,0.,1.],linear_velocity=[0.,0.,0.],angular_velocity=[0.,0.,0.]))
while time.monotonic()-r.start<7.9:
 r.acquire(1000+time.monotonic(),{'/World/base_link':object()});time.sleep(.025)
r.close()
"""
        child=subprocess.Popen([sys.executable,'-B','-c',code,str(HERE),str(self.d),json.dumps(c)],stdout=subprocess.PIPE,stderr=subprocess.PIPE,start_new_session=True)
        try:
            a=m.observe(self.d,c,enable_once=True)
            out,err=child.communicate(timeout=2);self.assertEqual(child.returncode,0,err)
            self.assertEqual(m.verify(self.d/'r29fixture.jsonl',c,a)['integrity'],'PASS')
            self.assertFalse(m.bounded_json(self.d/'capture.json')['enabled'])
            print(json.dumps(dict(fixture='healthy_real_process_timing',samples=a['final_status']['committed'],verdict=a['verdict'])))
        finally:
            if child.poll() is None:child.terminate();child.communicate(timeout=2)
    def test_watchdog_failure_latches_after_recovery(self):
        r=self.recorder();self.sample(r);w=m.Watchdog(self.c,100)
        with self.assertRaises(ValueError):w.inspect(m.bounded_json(self.d/'progress.json'),100.51)
        status=m.bounded_json(self.d/'progress.json');status.update(last_commit=100.52,stage_started=100.52)
        with self.assertRaises(ValueError):w.inspect(status,100.53)
    def test_final_status_mismatch_and_rehashed_corruption(self):
        r,a=self.healthy();bad=copy.deepcopy(a);bad['final_status']['committed']=31
        with self.assertRaisesRegex(ValueError,'FINAL_PROGRESS'):m.verify(r.path,self.c,bad)
        lines=[json.loads(z) for z in r.path.read_bytes().splitlines()];lines[1]['sequence']=True
        prefix=b''.join(m.encode(z) for z in lines[:-1]);lines[-1]['sha256']=hashlib.sha256(prefix).hexdigest();r.path.write_bytes(prefix+m.encode(lines[-1]))
        with self.assertRaisesRegex(ValueError,'SEQUENCE'):m.verify_journal(r.path,self.c)
    def test_nonfinite_body_and_missing_handle(self):
        def getter(*args):x=body();x['position'][0]=float('nan');return x
        r=self.recorder(getter)
        with self.assertRaises(ValueError):self.sample(r)
        self.assertEqual(m.bounded_json(self.d/'progress.json')['committed'],0)
    def test_suboperation_latency_and_total_are_measured(self):
        def getter(*args):self.clock.advance(.01);return body()
        r=self.recorder(getter)
        with patch.object(m.os,'fsync',side_effect=lambda fd:self.clock.advance(.01)):
            self.sample(r)
        self.assertAlmostEqual(r.last_timing['acquisition_end']-r.last_timing['acquisition_start'],.01)
        self.assertAlmostEqual(r.commits[0]['total_s'],.03)
        self.assertAlmostEqual(r.sums['total_s'],.03)
    def test_abrupt_acquisition_and_commit_exit(self):
        for stage in ('acquisition','commit'):
            with self.subTest(stage=stage),tempfile.TemporaryDirectory() as t:
                code='''import sys,json,os
sys.path.insert(0,sys.argv[1]);import truth_recorder as m
c=json.loads(sys.argv[3]);r=m.TimedRecorder(sys.argv[2],c,getter=lambda *args:os._exit(7))
if sys.argv[4]=='commit':
 r.getter=lambda *args:dict(position=[0.,0.,0.],quaternion=[0.,0.,0.,1.],linear_velocity=[0.,0.,0.],angular_velocity=[0.,0.,0.])
 m.os.fsync=lambda fd:os._exit(8)
r.acquire(1.,{'/World/base_link':object()})
'''
                c=contract();started=m.time.monotonic()
                result=subprocess.run([sys.executable,'-B','-c',code,str(HERE),t,json.dumps(c),stage],timeout=3,capture_output=True)
                self.assertEqual(result.returncode,7 if stage=='acquisition' else 8)
                status=m.bounded_json(Path(t)/'progress.json')
                with self.assertRaises(ValueError):m.Watchdog(c,started).inspect(status,m.time.monotonic()+.51)
                with self.assertRaises(ValueError):m.verify_journal(Path(t)/'r29fixture.jsonl',c)

if __name__=='__main__':unittest.main(verbosity=2)
