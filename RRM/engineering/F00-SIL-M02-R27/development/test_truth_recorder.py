import copy
import hashlib
import importlib.util
import json
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch

HERE=Path(__file__).resolve().parent
spec=importlib.util.spec_from_file_location('truth_recorder',HERE/'truth_recorder.py')
m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m)
ROOT=HERE.parents[3]
sys.path.insert(0,str(ROOT/'simulation/isaac-sim/launch_scripts'))


def contract():
 return dict(run_id='fixture',capture_id='fixture',epoch='epoch1',body_path='/World/base_link/body',
 position_frame='stage_world_ENU_declared',orientation_frame='body_to_stage_declared',
 linear_velocity_frame='stage_world_declared',angular_velocity_frame='RAW_UNREGISTERED',
 units=dict(position='m',linear_velocity='m/s',angular_velocity='rad/s',time='s',quaternion='xyzw'),
 source_kind='physx_dynamic_control',source_sha256=hashlib.sha256((HERE/'truth_recorder.py').read_bytes()).hexdigest(),configuration_sha256='b'*64,
 sample_period_s=.1,max_gap_s=.5,max_age_s=.1,max_records=128,max_bytes=3*1024*1024,max_duration_s=8)


def sample(t=1):
 return dict(sim_time_s=t,sim_now_s=t,monotonic_s=t+100,wall_s=t+1000,epoch='epoch1',
 body_path='/World/base_link/body',position=[1.,2.,3.],quaternion=[0.,0.,0.,1.],
 linear_velocity=[0.,0.,0.],angular_velocity=[0.,0.,0.])


class Integrity(unittest.TestCase):
 def setUp(self):self.temp=tempfile.TemporaryDirectory();self.addCleanup(self.temp.cleanup);self.p=Path(self.temp.name)/'capture.jsonl';self.c=contract()
 def good(self):
  r=m.Recorder(self.p,self.c);r.append(sample());r.append(sample(1.1));r.close();return r
 def test_roundtrip(self):
  self.good();self.assertEqual(m.verify(self.p,self.c)['samples'],2)
 def test_exclusive(self):
  self.good()
  with self.assertRaises(FileExistsError):m.Recorder(self.p,self.c)
 def test_missing_vectors(self):
  s=sample();del s['angular_velocity']
  with self.assertRaises(ValueError):m.sample_check(s,self.c)
 def test_invalid_samples(self):
  changes=[('sim_time_s',float('nan')),('position',[float('inf'),0,0]),('quaternion',[0,0,0,2]),('position',[1,2]),('epoch','reset'),('body_path','/estimator'),('wall_s',True)]
  for key,value in changes:
   with self.subTest(key=key,value=value):
    s=sample();s[key]=value
    with self.assertRaises(ValueError):m.sample_check(s,self.c)
 def test_stale_future(self):
  for now in [0,2]:
   s=sample();s['sim_now_s']=now
   with self.assertRaises(ValueError):m.sample_check(s,self.c)
 def test_clock_order_and_gap(self):
  for key,val in [('sim_time_s',1),('monotonic_s',100),('wall_s',999),('monotonic_s',102)]:
   s=sample(1.1);s[key]=val
   with self.assertRaises(ValueError):m.sample_check(s,self.c,sample())
 def test_units_frames_provenance(self):
  for key,value in [('units',dict(position='cm')),('source_kind','ros_odometry'),('source_sha256','bad'),('position_frame',''),('max_records',129),('max_duration_s',9)]:
   c=contract();c[key]=value
   with self.assertRaises(ValueError):m.contract_check(c)
 def test_changed_contract(self):
  self.good();c=contract();c['linear_velocity_frame']='different'
  with self.assertRaises(ValueError):m.verify(self.p,c)
 def test_corrupt_or_truncated(self):
  self.good();raw=self.p.read_bytes()
  for b in [raw[:-1],raw.splitlines(keepends=True)[0],raw.replace(b'1.0',b'9.0',1),raw+b'garbage\n']:
   self.p.write_bytes(b)
   with self.assertRaises((ValueError,KeyError,TypeError)):m.verify(self.p,self.c)
 def test_resigned_missing_sequence(self):
  self.good();rows=[json.loads(x) for x in self.p.read_bytes().splitlines()];rows[1]['sequence']=1
  prefix=b''.join(m.encode(r) for r in rows[:-1]);rows[-1]['sha256']=hashlib.sha256(prefix).hexdigest();self.p.write_bytes(prefix+m.encode(rows[-1]))
  with self.assertRaises(ValueError):m.verify(self.p,self.c)
 def test_abrupt_child_exit(self):
  import subprocess
  code="import importlib.util,json,os;spec=importlib.util.spec_from_file_location('m',%r);m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m);r=m.Recorder(%r,json.loads(%r));r.append(json.loads(%r));os._exit(7)" % (str(HERE/'truth_recorder.py'),str(self.p),json.dumps(self.c),json.dumps(sample()))
  result=subprocess.run([sys.executable,'-B','-c',code],timeout=3,capture_output=True)
  self.assertEqual(result.returncode,7)
  with self.assertRaises(ValueError):m.verify(self.p,self.c)
 def test_missing_end(self):
  r=m.Recorder(self.p,self.c);r.append(sample());r.file.close()
  with self.assertRaises(ValueError):m.verify(self.p,self.c)
 def test_shutdown_not_complete(self):
  r=m.Recorder(self.p,self.c);r.append(sample());r.close('simulation_closed')
  with self.assertRaises(ValueError):m.verify(self.p,self.c)
 def test_invalid_sample_latches(self):
  r=m.Recorder(self.p,self.c)
  with self.assertRaises(ValueError):r.append(sample(float('nan')))
  self.assertTrue(r.closed)
  with self.assertRaises(ValueError):r.append(sample())
 def test_write_failure(self):
  r=m.Recorder(self.p,self.c)
  with patch.object(m.os,'fsync',side_effect=OSError('disk')):
   with self.assertRaises(OSError):r.append(sample())
  self.assertTrue(r.closed)
  with self.assertRaises(ValueError):m.verify(self.p,self.c)
 def test_record_byte_duration_limits(self):
  c=contract();c['max_records']=1;r=m.Recorder(self.p,c);r.append(sample())
  with self.assertRaises(ValueError):r.append(sample(1.1))
  self.p.unlink();c=contract();c['max_bytes']=1800;r=m.Recorder(self.p,c)
  with self.assertRaises(ValueError):
   for i in range(10):r.append(sample(1+i*.1))
  self.p.unlink();c=contract();c['max_duration_s']=.15;r=m.Recorder(self.p,c);r.append(sample());r.append(sample(1.1))
  with self.assertRaises(ValueError):r.append(sample(1.2))


class Adapter(unittest.TestCase):
 def setUp(self):
  self.temp=tempfile.TemporaryDirectory();self.addCleanup(self.temp.cleanup);self.d=Path(self.temp.name);self.c=contract();(self.d/'contract.json').write_bytes(m.encode(self.c))
 def request(self,**changes):
  r=dict(run_id='fixture',capture_id='fixture',enabled=True);r.update(changes);(self.d/'capture.json').write_bytes(m.encode(r))
 def test_disabled(self):
  a=m.QualifiedTruthCapture(self.d);a.sample(1,{});self.assertFalse((self.d/'fixture.jsonl').exists())
 def test_wrong_request_no_retry(self):
  self.request(run_id='wrong');a=m.QualifiedTruthCapture(self.d)
  with self.assertRaises(ValueError):a.sample(1,{})
  self.assertTrue(a.failed)
 def test_getters_only_and_estimator_separation(self):
  from types import SimpleNamespace as NS
  class DC:
   def get_rigid_body(self,path):self.path=path;return 1
   def get_rigid_body_pose(self,b):return NS(p=NS(x=1,y=2,z=3),r=NS(x=0,y=0,z=0,w=1))
   def get_rigid_body_linear_velocity(self,b):return NS(x=4,y=5,z=6)
   def get_rigid_body_angular_velocity(self,b):return NS(x=7,y=8,z=9)
  dc=DC();vehicle=NS(get_dc_interface=lambda:dc,state=NS(position=[999]*3,attitude=[999]*4))
  out=m.read_physx(vehicle,'/World/base_link');self.assertEqual(out['position'],[1,2,3]);self.assertEqual(out['linear_velocity'],[4,5,6]);self.assertEqual(dc.path,'/World/base_link/body');self.assertNotIn('sensor_state_position_m',out)
 def test_missing_handle(self):
  from types import SimpleNamespace as NS
  vehicle=NS(get_dc_interface=lambda:NS(get_rigid_body=lambda p:0))
  with self.assertRaises(ValueError):m.read_physx(vehicle,'/World/base_link')
 def test_complete_and_pause(self):
  self.request();a=m.QualifiedTruthCapture(self.d);body={k:sample()[k] for k in ('position','quaternion','linear_velocity','angular_velocity')}
  with patch.object(m,'read_physx',return_value=body):
   for i in range(33):a.sample(1+i*.25,{'/World/base_link':object()},now=101+i*.25)
  self.assertEqual(m.verify(self.d/'fixture.jsonl',self.c)['samples'],32)
  (self.d/'fixture.jsonl').unlink();a=m.QualifiedTruthCapture(self.d)
  with self.assertRaises(ValueError):a.sample(1,{},playing=False)
 def test_trailing_gap_not_success(self):
  self.request();a=m.QualifiedTruthCapture(self.d);body={k:sample()[k] for k in ('position','quaternion','linear_velocity','angular_velocity')}
  with patch.object(m,'read_physx',return_value=body):
   a.sample(1,{'/World/base_link':object()},now=101)
   with self.assertRaises(ValueError):a.sample(9,{'/World/base_link':object()},now=109)
  with self.assertRaises(ValueError):m.verify(self.d/'fixture.jsonl',self.c)
 def test_high_rate_sampling_is_bounded(self):
  self.request();a=m.QualifiedTruthCapture(self.d);body={k:sample()[k] for k in ('position','quaternion','linear_velocity','angular_velocity')}
  with patch.object(m,'read_physx',return_value=body):
   for i in range(801):a.sample(1+i*.01,{'/World/base_link':object()},now=101+i*.01)
  result=m.verify(self.d/'fixture.jsonl',self.c);self.assertTrue(1<result['samples']<=81)
 def test_invalid_request_storage_and_startup(self):
  (self.d/'capture.json').write_text('{');a=m.QualifiedTruthCapture(self.d)
  with self.assertRaises(ValueError):a.sample(1,{})
  with self.assertRaises(ValueError):m.QualifiedTruthCapture(self.d,max_records=1)

if __name__=='__main__':unittest.main(verbosity=2)
